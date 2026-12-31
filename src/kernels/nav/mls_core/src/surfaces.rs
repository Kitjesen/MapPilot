use std::collections::BTreeMap;

use crate::fast_grid::{fast_set_with_capacity, ColumnGrid, FastHashSet};
use crate::{SurfaceCell, SurfaceConfig, SurfaceMap};

const MAX_LAYER_GRID_AREA: i64 = 64_000_000;
const DENSE_ALWAYS_AREA: i64 = 65_536;
const PARALLEL_CLOSE_CELLS: usize = 131_072;
const MAX_CLOSE_THREADS: usize = 8;
const MLS_THREADS_ENV: &str = "LINGTU_MLS_THREADS";

// Cap default fan-out to 2 workers on <= 4-core SBCs (e.g. RPi 5) so hole closing
// leaves headroom for SLAM/navd, while honoring LINGTU_MLS_THREADS in 1..=hw.
fn close_thread_budget(hw: usize, env_val: Option<&str>) -> usize {
    let hw = hw.max(1);
    match env_val.and_then(|s| s.trim().parse::<usize>().ok()) {
        Some(n) => n.clamp(1, hw),
        None if hw <= 4 => hw.clamp(1, 2),
        None => hw.min(MAX_CLOSE_THREADS),
    }
}

fn parallel_budget(work_items: usize) -> usize {
    if work_items >= PARALLEL_CLOSE_CELLS {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref()).max(1)
    } else {
        1
    }
}

#[inline]
fn closing_passes(config: SurfaceConfig) -> usize {
    if config.closing_radius_cells > 0.0 {
        config.closing_radius_cells.ceil() as usize
    } else {
        config.closing_passes as usize
    }
}

fn flatten_parts<T>(parts: Vec<Vec<T>>) -> Vec<T> {
    let total: usize = parts.iter().map(Vec::len).sum();
    let mut merged = Vec::with_capacity(total);
    for mut part in parts {
        merged.append(&mut part);
    }
    merged
}

fn run_layer_pool<L, Out, F>(layers: &[L], budget: usize, process: F) -> Vec<Out>
where
    L: Sync,
    Out: Send,
    F: Fn(&L, usize, &mut BitBuffers, &mut Vec<Out>) + Sync,
{
    if budget <= 1 || layers.len() == 1 {
        let inner = if layers.len() == 1 { budget } else { 1 };
        let mut buffers = BitBuffers::new();
        let mut out = Vec::new();
        for item in layers {
            process(item, inner, &mut buffers, &mut out);
        }
        return out;
    }
    let threads = budget.min(layers.len());
    let process_ref = &process;
    let parts: Vec<Vec<Out>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for tid in 0..threads {
            handles.push(scope.spawn(move || {
                let mut buffers = BitBuffers::new();
                let mut out = Vec::new();
                let mut idx = tid;
                while idx < layers.len() {
                    process_ref(&layers[idx], 1, &mut buffers, &mut out);
                    idx += threads;
                }
                out
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("layer pool worker panicked"))
            .collect()
    });
    flatten_parts(parts)
}

fn run_range_pool<Out, F>(len: usize, threads: usize, scan: F) -> Vec<Out>
where
    Out: Send,
    F: Fn(usize, usize) -> Vec<Out> + Sync,
{
    if threads <= 1 || len == 0 {
        return scan(0, len);
    }
    let chunk = len.div_ceil(threads);
    let scan_ref = &scan;
    let parts: Vec<Vec<Out>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let start = t * chunk;
            if start >= len {
                break;
            }
            let end = (start + chunk).min(len);
            handles.push(scope.spawn(move || scan_ref(start, end)));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("range pool worker panicked"))
            .collect()
    });
    flatten_parts(parts)
}

/// Extract observed surfaces and inferred cells using the DimOS surface rules.
pub fn extract_surfaces(occupied: &[SurfaceCell], config: SurfaceConfig) -> SurfaceMap {
    extract_surfaces_with_free(occupied, &[], config)
}

/// Extract surfaces while excluding observed free cells from inferred support.
pub fn extract_surfaces_with_free(
    occupied: &[SurfaceCell],
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
) -> SurfaceMap {
    let mut sorted = occupied.to_vec();
    sorted.sort_unstable();
    sorted.dedup();
    extract_surfaces_from_sorted_metric_with_traj(
        &sorted,
        known_free,
        config,
        None,
        1,
        None,
        &[],
        0.0,
    )
    .0
}

/// Per-voxel continuous elevation bounds for metric headroom and closing.
#[derive(Clone, Copy)]
pub(crate) struct MetricOccupied<'a> {
    pub(crate) grid: &'a ColumnGrid<(i32, u32)>,
    pub(crate) min_z: &'a [f32],
    pub(crate) max_z: &'a [f32],
    /// Mean observed Z per voxel used for continuous floor height (`occupied_z`).
    pub(crate) floor_z: &'a [f32],
    pub(crate) clearance_m: f32,
    pub(crate) step_limit_m: f32,
    pub(crate) resolution: f32,
}

impl MetricOccupied<'_> {
    /// True when no occupied voxel in `(x, y)` overlaps the candidate floor's
    /// vertical clearance envelope `(cand_z_m - 0.05, cand_z_m + clearance)`.
    #[inline]
    pub(crate) fn is_standable_with_clearance(self, x: i32, y: i32, cand_z_m: f32, clearance_m: f32) -> bool {
        let Some(levels) = self.grid.get(x, y) else {
            return true;
        };
        let lo_band = cand_z_m - 0.05;
        let hi_band = cand_z_m + clearance_m - 1e-4;
        for &(_, idx) in levels {
            let i = idx as usize;
            if self.max_z[i] > lo_band && self.min_z[i] < hi_band {
                return false;
            }
        }
        true
    }

    #[inline]
    pub(crate) fn is_standable_at(self, x: i32, y: i32, cand_z_m: f32) -> bool {
        self.is_standable_with_clearance(x, y, cand_z_m, self.clearance_m)
    }
}

const METRIC_CLOSE_PHASES: usize = 4;

#[inline]
fn metric_close_bin_width(res: f32) -> f32 {
    // Keep physical metric bin width >= 0.22 m even on fine 0.10 m grids: with 4
    // quarter-step phases (0.055 m offset), any sloping span <= 0.165 m shares a bin
    // at every Z shift while curbs/boxes >= 0.25 m remain strictly separated in all bins.
    (res * 1.1).max(0.22)
}

#[inline]
fn metric_close_bin(z_m: f32, bin_w: f32, phase: u8) -> i32 {
    let offset = (phase as f32) * (bin_w * 0.25);
    ((z_m - offset) / bin_w).floor() as i32
}

/// Extract surfaces from sorted `occupied_sorted` cells using continuous metric
/// headroom, Z-phase-invariant closing, metric cross-Z stair bridging, and
/// optional safety-gated walked-trajectory ground prior, returning optional 1:1
/// `inferred_z` elevations aligned with `SurfaceMap::inferred`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn extract_surfaces_from_sorted_metric_with_traj(
    occupied_sorted: &[SurfaceCell],
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
    metric_occ: Option<MetricOccupied<'_>>,
    trajectory: &[[f64; 3]],
    support_height_hint_m: f64,
) -> (SurfaceMap, ColumnGrid<i32>, Option<Vec<f32>>) {
    let columns = ColumnGrid::from_sorted_z(occupied_sorted);
    let mut observed = Vec::with_capacity(occupied_sorted.len() / 2 + 1);
    let mut observed_z = if metric_occ.is_some() {
        Vec::with_capacity(occupied_sorted.len() / 2 + 1)
    } else {
        Vec::new()
    };
    let mut by_z: BTreeMap<i32, Vec<(i32, i32)>> = BTreeMap::new();
    let mut by_phase: [BTreeMap<i32, Vec<(i32, i32)>>; METRIC_CLOSE_PHASES] =
        std::array::from_fn(|_| BTreeMap::new());

    let mut i = 0usize;
    while i < occupied_sorted.len() {
        let cx = occupied_sorted[i].x;
        let cy = occupied_sorted[i].y;
        let mut j = i + 1;
        while j < occupied_sorted.len()
            && occupied_sorted[j].x == cx
            && occupied_sorted[j].y == cy
        {
            j += 1;
        }
        for k in i..j {
            let z = occupied_sorted[k].z;
            let standable = if let Some(m) = metric_occ {
                k + 1 == j || (m.min_z[k + 1] - m.max_z[k]) >= m.clearance_m - 1e-4
            } else {
                k + 1 == j || occupied_sorted[k + 1].z - z > config.clearance_cells
            };
            if standable {
                observed.push(SurfaceCell::new(cx, cy, z));
                if let Some(m) = metric_occ {
                    let zm = m.floor_z[k];
                    observed_z.push(zm);
                    let bin_w = metric_close_bin_width(m.resolution);
                    for (p, map) in by_phase.iter_mut().enumerate() {
                        let bin = metric_close_bin(zm, bin_w, p as u8);
                        map.entry(bin).or_default().push((cx, cy));
                    }
                } else {
                    by_z.entry(z).or_default().push((cx, cy));
                }
            }
        }
        i = j;
    }
    // `occupied_sorted` is already in strict `(x, y, z)` order, so `observed` is already sorted.
    if let Some(m) = metric_occ {
        let obs_cols = ColumnGrid::from_sorted_indexed(&observed);
        let mut inferred_pairs = close_holes_metric(m, &obs_cols, &observed_z, &by_phase, config);
        bridge_cross_z_gaps_metric(
            &observed,
            &observed_z,
            &obs_cols,
            &mut inferred_pairs,
            m,
            config,
            resolution,
            max_step_cells,
        );
        if !trajectory.is_empty() {
            inject_trajectory_ground_prior(
                &observed_z,
                &obs_cols,
                &mut inferred_pairs,
                m,
                trajectory,
                support_height_hint_m,
            );
        }
        let mut inferred = Vec::with_capacity(inferred_pairs.len());
        let mut inferred_z = Vec::with_capacity(inferred_pairs.len());
        for (c, zm) in inferred_pairs {
            inferred.push(c);
            inferred_z.push(zm);
        }
        (SurfaceMap { observed, inferred }, columns, Some(inferred_z))
    } else {
        let mut inferred = close_holes(&columns, known_free, &by_z, config);
        bridge_cross_z_gaps(
            &observed,
            &mut inferred,
            &columns,
            known_free,
            config,
            resolution,
            max_step_cells,
        );
        (SurfaceMap { observed, inferred }, columns, None)
    }
}

struct BitBuffers {
    buf_a: Vec<u64>,
    buf_b: Vec<u64>,
    orig_mask: Vec<u64>,
}

impl BitBuffers {
    fn new() -> Self {
        Self {
            buf_a: Vec::new(),
            buf_b: Vec::new(),
            orig_mask: Vec::new(),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn extract_word_stripe_xy(
    w_start: usize,
    w_end: usize,
    h: usize,
    words_per_row: usize,
    gx0: i32,
    gy0: i32,
    buf_a: &[u64],
    orig_mask: &[u64],
    mut emit: impl FnMut(i32, i32),
) {
    if h == 0 || w_start >= w_end {
        return;
    }
    let mut active_rows: Vec<(usize, u64)> = Vec::new();
    for wi in w_start..w_end {
        let col_base = wi << 6;
        active_rows.clear();
        let mut col_union = 0u64;
        let mut idx = wi;
        for row in 0..h {
            let diff = buf_a[idx] & !orig_mask[idx];
            if diff != 0 {
                col_union |= diff;
                active_rows.push((row, diff));
            }
            idx += words_per_row;
        }
        if col_union == 0 {
            continue;
        }
        // Iterating ascending X-word -> ascending bit -> ascending row emits cells in
        // strict lexicographic `(x, y, z)` order without a trailing sort pass.
        let mut bits = col_union;
        while bits != 0 {
            let b = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let bit_mask = 1u64 << b;
            let x = gx0 + (col_base + b) as i32;
            for &(row, diff) in &active_rows {
                if (diff & bit_mask) == 0 {
                    continue;
                }
                let y = gy0 + row as i32;
                emit(x, y);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn extract_word_stripe(
    w_start: usize,
    w_end: usize,
    h: usize,
    words_per_row: usize,
    gx0: i32,
    gy0: i32,
    z: i32,
    buf_a: &[u64],
    orig_mask: &[u64],
    columns: &ColumnGrid<i32>,
    known_free_set: &FastHashSet<SurfaceCell>,
    clearance_cells: i32,
    out: &mut Vec<SurfaceCell>,
) {
    extract_word_stripe_xy(w_start, w_end, h, words_per_row, gx0, gy0, buf_a, orig_mask, |x, y| {
        let candidate = SurfaceCell::new(x, y, z);
        if (!known_free_set.is_empty() && known_free_set.contains(&candidate))
            || !is_standable(candidate, columns, clearance_cells)
        {
            return;
        }
        out.push(candidate);
    });
}

fn dilate_rows(
    src: &[u64],
    dst: &mut [u64],
    r0: usize,
    h: usize,
    words_per_row: usize,
    last_word_mask: u64,
) {
    let r_cnt = dst.len() / words_per_row;
    for dr in 0..r_cnt {
        let row = r0 + dr;
        let row_off = row * words_per_row;
        let dst_off = dr * words_per_row;
        let has_up = row > 0;
        let has_down = row + 1 < h;
        for wi in 0..words_per_row {
            let cur = src[row_off + wi];
            let from_left = (cur << 1) | if wi > 0 { src[row_off + wi - 1] >> 63 } else { 0 };
            let from_right = (cur >> 1)
                | if wi + 1 < words_per_row {
                    src[row_off + wi + 1] << 63
                } else {
                    0
                };
            let from_up = if has_up { src[row_off - words_per_row + wi] } else { 0 };
            let from_down = if has_down { src[row_off + words_per_row + wi] } else { 0 };
            let mut v = cur | from_left | from_right | from_up | from_down;
            if wi + 1 == words_per_row {
                v &= last_word_mask;
            }
            dst[dst_off + wi] = v;
        }
    }
}

fn erode_rows(src: &[u64], dst: &mut [u64], r0: usize, words_per_row: usize) {
    let r_cnt = dst.len() / words_per_row;
    for dr in 0..r_cnt {
        let row = r0 + dr;
        let row_off = row * words_per_row;
        let dst_off = dr * words_per_row;
        for wi in 0..words_per_row {
            let cur = src[row_off + wi];
            let from_left = (cur << 1) | if wi > 0 { src[row_off + wi - 1] >> 63 } else { 0 };
            let from_right = (cur >> 1)
                | if wi + 1 < words_per_row {
                    src[row_off + wi + 1] << 63
                } else {
                    0
                };
            let from_up = src[row_off - words_per_row + wi];
            let from_down = src[row_off + words_per_row + wi];
            dst[dst_off + wi] = cur & from_left & from_right & from_up & from_down;
        }
    }
}

/// Run bit-packed 2D 4-connected closing (`passes` dilations + `passes` erosions) into
/// `buffers`, returning `Some((gx0, gy0, h, words_per_row, row_workers))` when dense mode
/// fits within the density guard, or `None` when the caller should use the sparse HashSet path.
fn run_dense_close_2d(
    layer: &[(i32, i32)],
    passes: usize,
    inner_threads: usize,
    buffers: &mut BitBuffers,
) -> Option<(i32, i32, usize, usize, usize)> {
    let mut min_x = i32::MAX;
    let mut max_x = i32::MIN;
    let mut min_y = i32::MAX;
    let mut max_y = i32::MIN;
    for &(x, y) in layer {
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    let pad = passes as i32;
    let gx0 = min_x - pad;
    let gy0 = min_y - pad;
    let span_x = i64::from(max_x) - i64::from(min_x) + 1 + 2 * i64::from(pad);
    let span_y = i64::from(max_y) - i64::from(min_y) + 1 + 2 * i64::from(pad);
    let area = span_x.saturating_mul(span_y);

    // Density-gated choice: bit-packed dense processes 64 cells per word, so it
    // wins whenever the bounding box fits in L1 or its word count is proportional
    // to layer occupancy; huge ultra-sparse spans fall back to HashSet.
    let use_dense = area > 0
        && area <= MAX_LAYER_GRID_AREA
        && (area <= DENSE_ALWAYS_AREA || (area as usize / 64) <= layer.len().saturating_mul(64));
    if !use_dense {
        return None;
    }

    let w = span_x as usize;
    let h = span_y as usize;
    let words_per_row = (w + 63) / 64;
    let last_word_mask = if w % 64 == 0 {
        u64::MAX
    } else {
        (1u64 << (w % 64)) - 1
    };
    let total_words = h * words_per_row;
    buffers.buf_a.clear();
    buffers.buf_a.resize(total_words, 0);
    buffers.orig_mask.clear();
    buffers.orig_mask.resize(total_words, 0);
    for &(x, y) in layer {
        let row = (y - gy0) as usize;
        let col = (x - gx0) as usize;
        let wi = row * words_per_row + (col >> 6);
        let bit = 1u64 << (col & 63);
        buffers.buf_a[wi] |= bit;
        buffers.orig_mask[wi] |= bit;
    }
    buffers.buf_b.resize(total_words, 0);
    let row_workers = if inner_threads > 1 && h >= 128 && total_words >= 4096 {
        inner_threads.min(h / 32).max(1)
    } else {
        1
    };

    // Dilate `passes` rounds (4-connected), maintaining zero padding bits >= w.
    for _ in 0..passes {
        if row_workers > 1 {
            let src = buffers.buf_a.as_slice();
            let rows_per = h.div_ceil(row_workers);
            let chunk_words = rows_per * words_per_row;
            std::thread::scope(|scope| {
                for (tid, dst_chunk) in buffers.buf_b.chunks_mut(chunk_words).enumerate() {
                    let r0 = tid * rows_per;
                    scope.spawn(move || {
                        dilate_rows(src, dst_chunk, r0, h, words_per_row, last_word_mask);
                    });
                }
            });
        } else {
            dilate_rows(
                buffers.buf_a.as_slice(),
                buffers.buf_b.as_mut_slice(),
                0,
                h,
                words_per_row,
                last_word_mask,
            );
        }
        std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
    }

    // Erode `passes` rounds (4-connected). Border rows 0 and h-1 stay zero;
    // border cols 0 and w-1 are cleared by shift-in zeros and zero-padding bits >= w.
    for _ in 0..passes {
        if h > 0 {
            buffers.buf_b[..words_per_row].fill(0);
            if h > 1 {
                let last_row = (h - 1) * words_per_row;
                buffers.buf_b[last_row..last_row + words_per_row].fill(0);
            }
        }
        if h > 2 {
            let mid_dst = &mut buffers.buf_b[words_per_row..(h - 1) * words_per_row];
            if row_workers > 1 {
                let src = buffers.buf_a.as_slice();
                let rows_per = (h - 2).div_ceil(row_workers);
                let chunk_words = rows_per * words_per_row;
                std::thread::scope(|scope| {
                    for (tid, dst_chunk) in mid_dst.chunks_mut(chunk_words).enumerate() {
                        let r0 = 1 + tid * rows_per;
                        scope.spawn(move || erode_rows(src, dst_chunk, r0, words_per_row));
                    }
                });
            } else {
                erode_rows(buffers.buf_a.as_slice(), mid_dst, 1, words_per_row);
            }
        }
        std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
    }

    Some((gx0, gy0, h, words_per_row, row_workers))
}

fn run_sparse_close_2d(layer: &[(i32, i32)], passes: usize, mut emit: impl FnMut(i32, i32)) {
    let mut original = fast_set_with_capacity(layer.len());
    original.extend(layer.iter().copied());
    let mut closed = original.clone();
    for _ in 0..passes {
        let mut next = closed.clone();
        for &(x, y) in &closed {
            for nb in neighbors(x, y) {
                next.insert(nb);
            }
        }
        closed = next;
    }
    for _ in 0..passes {
        let mut next = fast_set_with_capacity(closed.len());
        for &(x, y) in &closed {
            if neighbors(x, y).iter().all(|cell| closed.contains(cell)) {
                next.insert((x, y));
            }
        }
        closed = next;
    }
    for &(x, y) in closed.difference(&original) {
        emit(x, y);
    }
}

#[allow(clippy::too_many_arguments)]
fn close_layer(
    z: i32,
    layer: &[(i32, i32)],
    passes: usize,
    columns: &ColumnGrid<i32>,
    known_free_set: &FastHashSet<SurfaceCell>,
    clearance_cells: i32,
    inner_threads: usize,
    buffers: &mut BitBuffers,
    inferred: &mut Vec<SurfaceCell>,
) {
    if let Some((gx0, gy0, h, words_per_row, row_workers)) =
        run_dense_close_2d(layer, passes, inner_threads, buffers)
    {
        if row_workers > 1 && words_per_row >= 8 {
            let buf_a = buffers.buf_a.as_slice();
            let orig_mask = buffers.orig_mask.as_slice();
            let extracted = run_range_pool(words_per_row, row_workers.min(words_per_row), |w0, w1| {
                let mut local = Vec::new();
                extract_word_stripe(
                    w0,
                    w1,
                    h,
                    words_per_row,
                    gx0,
                    gy0,
                    z,
                    buf_a,
                    orig_mask,
                    columns,
                    known_free_set,
                    clearance_cells,
                    &mut local,
                );
                local
            });
            inferred.extend_from_slice(&extracted);
        } else {
            extract_word_stripe(
                0,
                words_per_row,
                h,
                words_per_row,
                gx0,
                gy0,
                z,
                buffers.buf_a.as_slice(),
                buffers.orig_mask.as_slice(),
                columns,
                known_free_set,
                clearance_cells,
                inferred,
            );
        }
    } else {
        // Sparse fallback for extreme coordinate spans or ultra-sparse layers.
        run_sparse_close_2d(layer, passes, |x, y| {
            let candidate = SurfaceCell::new(x, y, z);
            if (!known_free_set.is_empty() && known_free_set.contains(&candidate))
                || !is_standable(candidate, columns, clearance_cells)
            {
                return;
            }
            inferred.push(candidate);
        });
    }
}

fn close_holes(
    columns: &ColumnGrid<i32>,
    known_free: &[SurfaceCell],
    by_z: &BTreeMap<i32, Vec<(i32, i32)>>,
    config: SurfaceConfig,
) -> Vec<SurfaceCell> {
    let passes = closing_passes(config);
    if passes == 0 || by_z.is_empty() {
        return Vec::new();
    }
    let known_free_set: FastHashSet<SurfaceCell> = if known_free.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(known_free.len());
        set.extend(known_free.iter().copied());
        set
    };
    let mut layers: Vec<(i32, &[(i32, i32)])> = by_z
        .iter()
        .filter(|(_, layer)| layer.len() >= 2)
        .map(|(&z, layer)| (z, layer.as_slice()))
        .collect();
    if layers.is_empty() {
        return Vec::new();
    }
    let total_cells: usize = layers.iter().map(|(_, l)| l.len()).sum();
    let budget = parallel_budget(total_cells);
    layers.sort_unstable_by(|a, b| b.1.len().cmp(&a.1.len()));

    let mut inferred = run_layer_pool(&layers, budget, |&(z, layer), inner, buffers, out| {
        close_layer(
            z,
            layer,
            passes,
            columns,
            &known_free_set,
            config.clearance_cells,
            inner,
            buffers,
            out,
        );
    });

    if !inferred.windows(2).all(|w| w[0] < w[1]) {
        inferred.sort_unstable();
        inferred.dedup();
    }
    inferred
}

const NEIGHBORS_8: [(i32, i32); 8] = [
    (-1, 0),
    (1, 0),
    (0, -1),
    (0, 1),
    (-1, -1),
    (-1, 1),
    (1, -1),
    (1, 1),
];

fn bridge_max_gap_cells(config: SurfaceConfig, resolution: Option<f64>) -> i32 {
    let passes = closing_passes(config);
    if passes == 0 {
        return 0;
    }
    let cap = (passes as i32).saturating_mul(2);
    if let Some(res) = resolution.filter(|r| r.is_finite() && *r > 0.0) {
        let by_empty = ((0.55 / res) + 1e-6).floor() as i32;
        let by_c2c = ((0.699 / res) - 1.0 + 1e-6).floor() as i32;
        by_empty.min(by_c2c).min(cap).max(0)
    } else {
        cap.min(2)
    }
}

fn scan_cross_z_bridges<Out, F>(
    observed: &[SurfaceCell],
    max_gap_cells: i32,
    bridge_pair: F,
) -> Vec<Out>
where
    Out: Send,
    F: Fn(usize, SurfaceCell, i32, i32, i32, &mut Option<bool>, &mut Vec<Out>, &mut Vec<Out>)
        + Sync,
{
    let bridge_ref = &bridge_pair;
    run_range_pool(observed.len(), parallel_budget(observed.len()), move |start, end| {
        let mut local_bridged = Vec::new();
        let mut step_buf = Vec::with_capacity(max_gap_cells as usize);
        for idx in start..end {
            let a = observed[idx];
            let mut a_has_nb = None;
            for (dx, dy) in [(1, 0), (0, 1)] {
                for gap in 1..=max_gap_cells {
                    bridge_ref(
                        idx,
                        a,
                        dx,
                        dy,
                        gap,
                        &mut a_has_nb,
                        &mut step_buf,
                        &mut local_bridged,
                    );
                }
            }
        }
        local_bridged
    })
}

/// Bridge 1-2 cell unobserved stair-tread gaps across distinct Z slices along cardinal XY axes.
///
/// 2D per-Z morphological closing cannot fill a missing stair tread between `z1` and `z2 != z1`.
/// Strictly caps bridged gaps to `<= 0.55 m` empty span and `< 0.70 m` center-to-center so large
/// voids (e.g. TGS `control_large_gap`) remain rejected, and verifies every interpolated tread
/// has clear vertical headroom and no occupied obstacle in the gap column.
fn bridge_cross_z_gaps(
    observed: &[SurfaceCell],
    inferred: &mut Vec<SurfaceCell>,
    columns: &ColumnGrid<i32>,
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
) {
    let max_gap_cells = bridge_max_gap_cells(config, resolution);
    if max_gap_cells <= 0 || observed.len() < 2 {
        return;
    }

    let per_hop = max_step_cells.clamp(1, 3);
    let max_rise_m_cells = resolution
        .filter(|r| r.is_finite() && *r > 0.0)
        .map_or(i32::MAX, |r| ((0.65 / r) + 1e-6).floor() as i32);

    let known_free_set: FastHashSet<SurfaceCell> = if known_free.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(known_free.len());
        set.extend(known_free.iter().copied());
        set
    };
    let obs_cols = ColumnGrid::from_sorted_z(observed);
    let inf_cols = if inferred.is_empty() {
        ColumnGrid::Empty
    } else {
        ColumnGrid::from_sorted_z(inferred)
    };
    // Reject bridging into a column that already has an observed surface within +-1 voxel
    // of `zk` (prevents emitting phantom mid-air steps above flat floors in front of sheer
    // >= 0.35 m curbs/boxes or under overhead obstacles), while only deduplicating exact Z
    // against 2-D inferred cells so horizontal closing shadows never block real stair risers.
    let has_existing_near = |x: i32, y: i32, z: i32| -> bool {
        obs_cols
            .get(x, y)
            .is_some_and(|lvls| lvls.iter().any(|&ez| (ez - z).abs() <= 1))
            || inf_cols.contains_z(x, y, z)
    };
    // Exclude isolated 1-cell floating tree-canopy / noise specks (0 surface neighbors on
    // BOTH endpoints) from seeding cross-Z bridges while preserving sparse real LiDAR stairs.
    let has_neighbor = |seed: SurfaceCell| -> bool {
        NEIGHBORS_8.iter().any(|&(dx, dy)| {
            let (nx, ny) = (seed.x + dx, seed.y + dy);
            [&obs_cols, &inf_cols].into_iter().any(|src| {
                src.get(nx, ny)
                    .is_some_and(|lvls| lvls.iter().any(|&nz| (nz - seed.z).abs() <= per_hop))
            })
        })
    };

    let bridged = scan_cross_z_bridges(
        observed,
        max_gap_cells,
        |_idx, a, dx, dy, gap, a_has_nb, step_zs, local_bridged| {
            let span = gap + 1;
            let tx = a.x + dx * span;
            let ty = a.y + dy * span;
            let Some(targets) = obs_cols.get(tx, ty) else {
                return;
            };
            let max_dz = per_hop.saturating_mul(span).min(max_rise_m_cells);
            for &z2 in targets {
                let dz = z2 - a.z;
                if dz == 0 || dz.abs() > max_dz {
                    continue;
                }
                let a_nb = *a_has_nb.get_or_insert_with(|| has_neighbor(a));
                if !a_nb && !has_neighbor(SurfaceCell::new(tx, ty, z2)) {
                    continue;
                }
                let base_z = a.z.min(z2);
                step_zs.clear();
                let mut prev_z = a.z;
                let mut valid = true;
                for k in 1..=gap {
                    let zk = a.z + ((dz * k) as f32 / span as f32).round() as i32;
                    if (zk - prev_z).abs() > per_hop {
                        valid = false;
                        break;
                    }
                    let mx = a.x + dx * k;
                    let my = a.y + dy * k;
                    let cand = SurfaceCell::new(mx, my, zk);
                    // Do not bridge over a real pit/trench floor observed >= 2 cells
                    // below the lower bank (solid masonry/riser voxels 1 cell below are
                    // not trenches).
                    let has_trench_below = obs_cols.get(mx, my).is_some_and(|lvls| {
                        lvls.iter().any(|&ez| {
                            let drop = base_z - ez;
                            drop >= 2 && drop <= config.clearance_cells
                        })
                    });
                    if has_existing_near(mx, my, zk)
                        || columns.contains_z(mx, my, zk)
                        || has_trench_below
                        || (!known_free_set.is_empty() && known_free_set.contains(&cand))
                        || !is_standable(cand, columns, config.clearance_cells)
                    {
                        valid = false;
                        break;
                    }
                    step_zs.push(cand);
                    prev_z = zk;
                }
                if valid && (z2 - prev_z).abs() <= per_hop {
                    local_bridged.append(step_zs);
                }
            }
        },
    );

    if !bridged.is_empty() {
        inferred.extend_from_slice(&bridged);
        inferred.sort_unstable();
        inferred.dedup();
    }
}

/// True when `(x, y)` has an observed floor/trench/pit surface `>= 0.30 m` below `cand_z`
/// that is NOT a continuing lower-story ceiling/floor slab extending underneath adjacent
/// observed upper floor.
#[inline]
fn has_trench_below_metric(
    x: i32,
    y: i32,
    cand_z: f32,
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
    from_traj_prior: bool,
) -> bool {
    let Some(lvls) = obs_cols.get(x, y) else {
        return false;
    };
    lvls.iter().any(|&(_, oidx)| {
        let oz = obs_z[oidx as usize];
        let drop = cand_z - oz;
        if drop < 0.30 {
            return false;
        }
        // Reject (0.60, 0.90) outside trajectory-prior (desks over floor in close_holes)
        // and ground-backed [0.30, 0.60] curbs/retaining walls.
        if drop > 0.60 && drop < 0.90 && !from_traj_prior {
            return true;
        }
        if drop <= 0.60
            && metric.grid.get(x, y).is_some_and(|m| {
                m.iter().any(|&(_, i)| {
                    metric.max_z[i as usize] > oz - 0.60 && metric.min_z[i as usize] < oz - 0.15
                })
            })
        {
            return true;
        }
        let r_scan = if drop >= 0.55 {
            (1.0 / metric.resolution.max(0.05)).ceil().clamp(4.0, 10.0) as i32
        } else {
            (0.50 / metric.resolution.max(0.05)).ceil().clamp(3.0, 5.0) as i32
        };
        let min_under = if drop > 0.60 && drop < 0.90 { 4 } else { 2 };
        let (mut ceil_hits, mut under_count) = (0usize, 0usize);
        for dx in -r_scan..=r_scan {
            for dy in -r_scan..=r_scan {
                let (nx, ny) = (x + dx, y + dy);
                if drop >= 1.80
                    && metric.grid.get(nx, ny).is_some_and(|m| {
                        m.iter().any(|&(_, i)| {
                            let cz = metric.max_z[i as usize];
                            cz >= oz + 1.80 && cz <= cand_z - 0.30
                        })
                    })
                {
                    ceil_hits += 1;
                    if ceil_hits >= 2 {
                        return false;
                    }
                }
                if (dx != 0 || dy != 0)
                    && obs_cols.get(nx, ny).is_some_and(|n| {
                        n.iter()
                            .any(|&(_, i)| (obs_z[i as usize] - cand_z).abs() <= 0.25)
                    })
                    && metric.grid.get(nx, ny).is_some_and(|m| {
                        m.iter().any(|&(_, i)| {
                            (metric.max_z[i as usize] - oz).abs() <= 0.20
                                || (metric.floor_z[i as usize] - oz).abs() <= 0.20
                        })
                    })
                {
                    under_count += 1;
                    if under_count >= min_under {
                        return false;
                    }
                }
            }
        }
        true
    })
}

#[derive(Clone, Copy)]
struct RawMetricCandidate {
    x: i32,
    y: i32,
    approx_z: f32,
    layer_id: i32,
    phase: u8,
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn close_layer_metric_candidate(
    x: i32,
    y: i32,
    layer_id: i32,
    phase: u8,
    passes: i32,
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
) -> Option<(SurfaceCell, f32)> {
    let res = metric.resolution;
    let bin_w = metric_close_bin_width(res);
    let max_r = passes.clamp(1, 6);
    let mut sum = 0.0_f32;
    let mut cnt = 0u32;
    for r in 1..=max_r {
        for dx in -r..=r {
            for dy in -r..=r {
                if dx.abs().max(dy.abs()) != r {
                    continue;
                }
                let Some(lvls) = obs_cols.get(x + dx, y + dy) else {
                    continue;
                };
                for &(_, idx) in lvls {
                    let zm = obs_z[idx as usize];
                    if metric_close_bin(zm, bin_w, phase) == layer_id {
                        sum += zm;
                        cnt += 1;
                    }
                }
            }
        }
        if cnt > 0 {
            break;
        }
    }
    let cand_z = if cnt > 0 {
        sum / cnt as f32
    } else {
        (layer_id as f32 + 0.5) * bin_w + (phase as f32) * (bin_w * 0.25)
    };
    let cz = (cand_z / res - 0.5).floor() as i32;
    let cell = SurfaceCell::new(x, y, cz);
    // Reject stacking near an existing observed floor in the same column before checking
    // standability and the bounded trench neighborhood scan.
    let has_nearby_obs = obs_cols.get(x, y).is_some_and(|lvls| {
        lvls.iter()
            .any(|&(oz_cell, idx)| oz_cell == cz || (cand_z - obs_z[idx as usize]).abs() < 0.30)
    });
    if has_nearby_obs
        || !metric.is_standable_at(x, y, cand_z)
        || has_trench_below_metric(x, y, cand_z, metric, obs_cols, obs_z, false)
    {
        return None;
    }
    Some((cell, cand_z))
}

#[allow(clippy::too_many_arguments)]
fn collect_layer_metric_candidates(
    layer_id: i32,
    phase: u8,
    bin_w: f32,
    layer: &[(i32, i32)],
    passes: usize,
    inner_threads: usize,
    buffers: &mut BitBuffers,
    raw_out: &mut Vec<RawMetricCandidate>,
) {
    let approx_z = (layer_id as f32 + 0.5) * bin_w + (phase as f32) * (bin_w * 0.25);
    let push_cand = |x: i32, y: i32| {
        raw_out.push(RawMetricCandidate {
            x,
            y,
            approx_z,
            layer_id,
            phase,
        });
    };
    if let Some((gx0, gy0, h, words_per_row, _)) =
        run_dense_close_2d(layer, passes, inner_threads, buffers)
    {
        extract_word_stripe_xy(
            0,
            words_per_row,
            h,
            words_per_row,
            gx0,
            gy0,
            buffers.buf_a.as_slice(),
            buffers.orig_mask.as_slice(),
            push_cand,
        );
    } else {
        run_sparse_close_2d(layer, passes, push_cand);
    }
}

/// Deduplicate inferred `(cell, z_m)` pairs in strict `(x, y, z)` order, collapsing
/// same-column near-duplicates (`<= 0.12 m`) emitted by overlapping phase bins.
fn dedup_inferred_metric(mut pairs: Vec<(SurfaceCell, f32)>) -> Vec<(SurfaceCell, f32)> {
    pairs.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    let mut out: Vec<(SurfaceCell, f32)> = Vec::with_capacity(pairs.len());
    for (cell, zm) in pairs {
        if let Some(&(prev_c, prev_z)) = out.last() {
            if prev_c == cell
                || (prev_c.x == cell.x && prev_c.y == cell.y && (zm - prev_z).abs() <= 0.12)
            {
                continue;
            }
        }
        out.push((cell, zm));
    }
    out
}

/// Z-phase-invariant 2D hole closing over 4 quarter-shifted overlapping bins of width
/// `1.1 * res` so flat floors and ramps spanning `<= 0.165 m` always share at least one
/// bin regardless of world Z shift, while curbs >= 0.25 m remain strictly separated.
/// Deduplicates `(x, y, approx_z)` candidates across all 4 phases BEFORE running the
/// neighbor ring & bounded trench verification.
fn close_holes_metric(
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
    by_phase: &[BTreeMap<i32, Vec<(i32, i32)>>; METRIC_CLOSE_PHASES],
    config: SurfaceConfig,
) -> Vec<(SurfaceCell, f32)> {
    let passes = closing_passes(config);
    if passes == 0 || by_phase.iter().all(BTreeMap::is_empty) {
        return Vec::new();
    }
    let mut layers: Vec<(i32, u8, &[(i32, i32)])> = Vec::new();
    for (p, map) in by_phase.iter().enumerate() {
        for (&bin, layer) in map {
            if layer.len() >= 2 {
                layers.push((bin, p as u8, layer.as_slice()));
            }
        }
    }
    if layers.is_empty() {
        return Vec::new();
    }
    let total_cells: usize = layers.iter().map(|(_, _, l)| l.len()).sum();
    let budget = parallel_budget(total_cells);
    layers.sort_unstable_by(|a, b| b.2.len().cmp(&a.2.len()));
    let bin_w = metric_close_bin_width(metric.resolution);

    // Stage 1: collect lightweight bit-packed 2D closing candidates across all phases.
    let mut raw_cands: Vec<RawMetricCandidate> =
        run_layer_pool(&layers, budget, |&(layer_id, phase, layer), inner, buffers, out| {
            collect_layer_metric_candidates(
                layer_id,
                phase,
                bin_w,
                layer,
                passes,
                inner,
                buffers,
                out,
            );
        });
    if raw_cands.is_empty() {
        return Vec::new();
    }

    // Stage 2: deduplicate `(x, y, approx_z)` across the 4 overlapping phases BEFORE
    // running ring neighbor elevation lookup, standability, and trench checks.
    raw_cands.sort_unstable_by(|a, b| {
        a.x.cmp(&b.x)
            .then_with(|| a.y.cmp(&b.y))
            .then_with(|| a.approx_z.total_cmp(&b.approx_z))
            .then_with(|| a.phase.cmp(&b.phase))
    });
    let mut unique_cands: Vec<RawMetricCandidate> = Vec::with_capacity(raw_cands.len() / 2 + 1);
    for c in raw_cands {
        if let Some(prev) = unique_cands.last() {
            if prev.x == c.x && prev.y == c.y && (c.approx_z - prev.approx_z).abs() <= 0.12 {
                continue;
            }
        }
        unique_cands.push(c);
    }

    // Stage 3: verify deduplicated candidates (in parallel when large).
    let pad = passes as i32;
    let verify_threads = if budget <= 1 || unique_cands.len() < 4096 {
        1
    } else {
        budget.min(unique_cands.len() / 1024).max(1)
    };
    let unique_ref = unique_cands.as_slice();
    let verified = run_range_pool(unique_ref.len(), verify_threads, |start, end| {
        let mut out = Vec::with_capacity(end - start);
        for c in &unique_ref[start..end] {
            if let Some(pair) = close_layer_metric_candidate(
                c.x,
                c.y,
                c.layer_id,
                c.phase,
                pad,
                metric,
                obs_cols,
                obs_z,
            ) {
                out.push(pair);
            }
        }
        out
    });

    dedup_inferred_metric(verified)
}

#[allow(clippy::too_many_arguments)]
fn bridge_cross_z_gaps_metric(
    observed: &[SurfaceCell],
    observed_z: &[f32],
    obs_cols: &ColumnGrid<(i32, u32)>,
    inferred: &mut Vec<(SurfaceCell, f32)>,
    metric: MetricOccupied<'_>,
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
) {
    let eff_res = resolution
        .filter(|r| r.is_finite() && *r > 0.0)
        .or_else(|| (metric.resolution > 0.0).then_some(f64::from(metric.resolution)));
    let max_gap_cells = bridge_max_gap_cells(config, eff_res);
    if max_gap_cells <= 0 || observed.len() < 2 {
        return;
    }

    let per_hop_m = if metric.step_limit_m > 0.0 {
        metric.step_limit_m
    } else {
        max_step_cells.clamp(1, 3) as f32 * metric.resolution
    };
    let inf_cells: Vec<SurfaceCell> = inferred.iter().map(|&(c, _)| c).collect();
    let inf_cols = if inf_cells.is_empty() {
        ColumnGrid::Empty
    } else {
        ColumnGrid::from_sorted_indexed(&inf_cells)
    };
    let inf_slice = inferred.as_slice();
    let has_existing_near = |x: i32, y: i32, z_m: f32| -> bool {
        obs_cols.get(x, y).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(_, idx)| (observed_z[idx as usize] - z_m).abs() <= 0.25)
        }) || inf_cols.get(x, y).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(_, idx)| (inf_slice[idx as usize].1 - z_m).abs() <= 0.15)
        })
    };
    let has_neighbor = |seed: SurfaceCell, seed_z: f32| -> bool {
        NEIGHBORS_8.iter().any(|&(dx, dy)| {
            let (nx, ny) = (seed.x + dx, seed.y + dy);
            obs_cols.get(nx, ny).is_some_and(|lvls| {
                lvls.iter()
                    .any(|&(_, idx)| (observed_z[idx as usize] - seed_z).abs() <= per_hop_m + 1e-4)
            }) || inf_cols.get(nx, ny).is_some_and(|lvls| {
                lvls.iter()
                    .any(|&(_, idx)| (inf_slice[idx as usize].1 - seed_z).abs() <= per_hop_m + 1e-4)
            })
        })
    };

    let bridged = scan_cross_z_bridges(
        observed,
        max_gap_cells,
        |idx, a, dx, dy, gap, a_has_nb, step_zs, local_bridged| {
            let z1 = observed_z[idx];
            let span = gap + 1;
            let tx = a.x + dx * span;
            let ty = a.y + dy * span;
            let Some(targets) = obs_cols.get(tx, ty) else {
                return;
            };
            let span_m = span as f32 * metric.resolution;
            let max_dz_m = (per_hop_m * span as f32)
                .min(per_hop_m.max(span_m * 1.15))
                .min(0.65)
                + 1e-4;
            for &(cz2, idx2) in targets {
                let z2 = observed_z[idx2 as usize];
                let dz_m = z2 - z1;
                if dz_m.abs() < 0.01 || dz_m.abs() > max_dz_m {
                    continue;
                }
                let a_nb = *a_has_nb.get_or_insert_with(|| has_neighbor(a, z1));
                if !a_nb && !has_neighbor(SurfaceCell::new(tx, ty, cz2), z2) {
                    continue;
                }
                let base_z_m = z1.min(z2);
                step_zs.clear();
                let mut valid = true;
                for k in 1..=gap {
                    let z_k_m = z1 + dz_m * (k as f32 / span as f32);
                    let zk = (z_k_m / metric.resolution - 0.5).floor() as i32;
                    let mx = a.x + dx * k;
                    let my = a.y + dy * k;
                    let cand = SurfaceCell::new(mx, my, zk);
                    if has_existing_near(mx, my, z_k_m)
                        || !metric.is_standable_at(mx, my, z_k_m)
                        || has_trench_below_metric(
                            mx, my, base_z_m, metric, obs_cols, observed_z, false,
                        )
                    {
                        valid = false;
                        break;
                    }
                    step_zs.push((cand, z_k_m));
                }
                if valid {
                    local_bridged.append(step_zs);
                }
            }
        },
    );

    if !bridged.is_empty() {
        inferred.extend_from_slice(&bridged);
        let deduped = dedup_inferred_metric(std::mem::take(inferred));
        *inferred = deduped;
    }
}

/// Fill unobserved walked-corridor ground blind spots using mapping trajectory poses.
///
/// Auto-estimates sensor height above ground from measured surfaces under the trajectory,
/// then inserts walked-corridor support ONLY where `metric.is_standable_at` confirms zero
/// body-height obstacles, no nearby trench sits below, and measured support exists near
/// the segment endpoints. Never overrides walls, closed doors, or dynamic obstacles.
fn inject_trajectory_ground_prior(
    observed_z: &[f32],
    obs_cols: &ColumnGrid<(i32, u32)>,
    inferred: &mut Vec<(SurfaceCell, f32)>,
    metric: MetricOccupied<'_>,
    trajectory: &[[f64; 3]],
    support_height_hint_m: f64,
) {
    if trajectory.is_empty() || metric.resolution <= 0.0 {
        return;
    }
    let res = f64::from(metric.resolution);
    let r_probe = ((0.25 / res).round() as i32).clamp(1, 3);
    let r_witness = ((0.80 / res).round() as i32).clamp(2, 8);

    // 1. Auto-estimate sensor height above ground from measured hits under the trajectory.
    let Some(sensor_h) = crate::pcd::estimate_trajectory_sensor_height(
        trajectory,
        res,
        support_height_hint_m,
        |cx, cy, visit| {
            if let Some(lvls) = obs_cols.get(cx, cy) {
                for &(_, oidx) in lvls {
                    visit(observed_z[oidx as usize]);
                }
            }
        },
    ) else {
        return;
    };

    // Detect continuous sloped stair segments along the walked trajectory so stacked
    // multi-level flights keep strict vertical sheet separation and are never mis-flagged
    // as underground craters by higher treads ahead in the 0.30..0.70 m ring.
    let mut on_stair_seg = vec![false; trajectory.len()];
    for k in 0..trajectory.len() {
        let lo = k.saturating_sub(2);
        let hi = (k + 2).min(trajectory.len() - 1);
        if hi > lo {
            let a = trajectory[lo];
            let b = trajectory[hi];
            let dxy = (b[0] - a[0]).hypot(b[1] - a[1]);
            let dz = (b[2] - a[2]).abs();
            if dxy <= 2.40 && dz >= 0.12 && (dz / dxy.max(0.20)) >= 0.18 {
                on_stair_seg[k] = true;
            }
        }
    }

    // 2. Anchor each pose's ground Z to nearby measured support when present.
    let mut pose_gz = Vec::with_capacity(trajectory.len());
    let mut pose_witness = Vec::with_capacity(trajectory.len());
    let r_ring_hi = (0.70 / res).ceil().clamp(2.0, 14.0) as i32;
    let r_ring_lo_sq = (0.30 / res) * (0.30 / res);
    let r_ring_hi_sq = (0.70 / res) * (0.70 / res);
    // True when `(cx, cy, gz)` sits > 0.15 m below an observed floor surrounding it in
    // >= 3 of 4 XY quadrants (0.30..0.70 m ring) with zero observed floor near/below `gz`.
    // Distinguishes a real crouched-pose underground crater from a 1-sided stairwell wall
    // ledge or higher adjacent stair tread.
    let is_under_ring_floor = |cx: i32, cy: i32, gz: f32| -> bool {
        let mut quad_mask = 0u8;
        for dx in -r_ring_hi..=r_ring_hi {
            for dy in -r_ring_hi..=r_ring_hi {
                let d2 = f64::from(dx * dx + dy * dy);
                if d2 < r_ring_lo_sq - 1e-6 || d2 > r_ring_hi_sq + 1e-6 {
                    continue;
                }
                let Some(lvls) = obs_cols.get(cx + dx, cy + dy) else {
                    continue;
                };
                for &(_, oidx) in lvls {
                    let oz = observed_z[oidx as usize];
                    if oz >= gz - 0.45 && oz <= gz + 0.15 {
                        return false;
                    }
                    if oz > gz + 0.15 && oz <= gz + 0.70 {
                        let q = u8::from(dx >= 0) | (u8::from(dy >= 0) << 1);
                        quad_mask |= 1u8 << q;
                    }
                }
            }
        }
        quad_mask.count_ones() >= 3
    };

    for (k, &[px, py, pz]) in trajectory.iter().enumerate() {
        let cx0 = (px / res).floor() as i32;
        let cy0 = (py / res).floor() as i32;
        let est_gz = pz as f32 - sensor_h;
        let stair = on_stair_seg[k];
        let max_probe_diff = if stair { 0.18_f32 } else { 0.25_f32 };
        let max_witness_diff = if stair { 0.28_f32 } else { 0.50_f32 };
        // On sloped stairs, only snap to observed ground in the pose's own column so a
        // blind tread keeps its continuous `pz - sensor_h` elevation instead of pulling
        // onto an adjacent riser (+/-0.16 m) and breaking step-height continuity.
        let r_snap = if stair { 0 } else { r_probe };
        let mut best_diff = max_probe_diff;
        let mut snapped = est_gz;
        for dx in -r_snap..=r_snap {
            for dy in -r_snap..=r_snap {
                let Some(lvls) = obs_cols.get(cx0 + dx, cy0 + dy) else {
                    continue;
                };
                for &(_, oidx) in lvls {
                    let gz = observed_z[oidx as usize];
                    let diff = (gz - est_gz).abs();
                    if diff < best_diff {
                        best_diff = diff;
                        snapped = gz;
                    }
                }
            }
        }
        let mut has_witness = best_diff < max_probe_diff;
        if !has_witness {
            let mut witness_z: Option<f32> = None;
            let mut witness_diff = f32::INFINITY;
            let mut witness_d2 = i32::MAX;
            for dx in -r_witness..=r_witness {
                for dy in -r_witness..=r_witness {
                    let Some(lvls) = obs_cols.get(cx0 + dx, cy0 + dy) else {
                        continue;
                    };
                    let d2 = dx * dx + dy * dy;
                    for &(_, oidx) in lvls {
                        let oz = observed_z[oidx as usize];
                        let diff = (oz - est_gz).abs();
                        if diff <= max_witness_diff
                            && (diff + 1e-4 < witness_diff
                                || ((diff - witness_diff).abs() <= 1e-4 && d2 < witness_d2))
                        {
                            witness_diff = diff;
                            witness_d2 = d2;
                            witness_z = Some(oz);
                        }
                    }
                }
            }
            if let Some(wz) = witness_z {
                has_witness = true;
                // On flat ground, only snap upward onto an observed floor when surrounded in
                // >= 3 quadrants (real crouched/lying-down crater), never onto a 1-sided
                // stairwell wall sill.
                if !stair && wz > est_gz + 0.15 && is_under_ring_floor(cx0, cy0, est_gz) {
                    snapped = wz;
                }
            }
        }
        pose_gz.push(snapped);
        pose_witness.push(has_witness);
    }

    // Bridge bounded blind spans (e.g. un-scanned stair landings) strictly anchored on
    // both ends by real observed support and continuous walked motion.
    let mut run_start = 0usize;
    while run_start < trajectory.len() {
        if pose_witness[run_start] {
            run_start += 1;
            continue;
        }
        let mut run_end = run_start;
        while run_end + 1 < trajectory.len() && !pose_witness[run_end + 1] {
            run_end += 1;
        }
        if run_start > 0
            && run_end + 1 < trajectory.len()
            && pose_witness[run_start - 1]
            && pose_witness[run_end + 1]
        {
            let mut span_3d = 0.0_f64;
            let mut continuous = true;
            for k in (run_start - 1)..=run_end {
                let a = trajectory[k];
                let b = trajectory[k + 1];
                let step = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
                if step > 1.5 {
                    continuous = false;
                    break;
                }
                span_3d += step;
            }
            if continuous && span_3d <= 4.5 {
                for w in &mut pose_witness[run_start..=run_end] {
                    *w = true;
                }
            }
        }
        run_start = run_end + 1;
    }

    let has_obs_near = |cx: i32, cy: i32, gz: f32| -> bool {
        obs_cols.get(cx, cy).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(_, oidx)| (observed_z[oidx as usize] - gz).abs() <= 0.16)
        })
    };
    let has_trench_below = |cx: i32, cy: i32, gz: f32| -> bool {
        has_trench_below_metric(cx, cy, gz, metric, obs_cols, observed_z, true)
    };

    // Blind centerline extrusion stays strictly within the robot's walked footprint
    // (`<= 0.20 m`), and wider lateral cells (`0.20..0.45 m`) are emitted ONLY when
    // either observed floor at matching Z (`|z - gz| <= 0.30 m`) exists outward within
    // `1.40 m`, or a real vertical enclosing wall (`max_z >= gz + 0.50 m`) bounds the
    // corridor within `0.60 m` with zero drop/trench before it (never cantilevering past
    // open drops, cliffs, or loading docks).
    const BLIND_CENTER_HW: f64 = 0.20;
    const MAX_LATERAL_HW: f64 = 0.45;
    const OUTWARD_WITNESS_MAX: f64 = 1.40;
    const ENCLOSING_WALL_MAX: f64 = 0.60;
    const POSE_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (0.7071, 0.7071),
        (0.7071, -0.7071),
        (-0.7071, 0.7071),
        (-0.7071, -0.7071),
    ];
    let lat_steps = (MAX_LATERAL_HW / (0.5 * res)).ceil() as i32;
    let witness_steps = (OUTWARD_WITNESS_MAX / (0.5 * res)).ceil() as i32;
    let has_outward_floor = |x: f64, y: f64, dir_x: f64, dir_y: f64, gz: f32| -> bool {
        for s in 1..=witness_steps {
            let d = f64::from(s) * 0.5 * res;
            if d > OUTWARD_WITNESS_MAX + 1e-6 {
                break;
            }
            let cx = ((x + dir_x * d) / res).floor() as i32;
            let cy = ((y + dir_y * d) / res).floor() as i32;
            if has_trench_below(cx, cy, gz) {
                return false;
            }
            if let Some(lvls) = obs_cols.get(cx, cy) {
                if lvls
                    .iter()
                    .any(|&(_, oidx)| (observed_z[oidx as usize] - gz).abs() <= 0.30)
                {
                    return true;
                }
            }
            if !metric.is_standable_at(cx, cy, gz) {
                if d <= ENCLOSING_WALL_MAX + 1e-6 {
                    return metric.grid.get(cx, cy).is_some_and(|m_lvls| {
                        m_lvls
                            .iter()
                            .any(|&(_, midx)| metric.max_z[midx as usize] >= gz + 0.50)
                    });
                }
                return false;
            }
        }
        false
    };

    let stair_center_clearance = (metric.clearance_m - 0.10).max(0.45);
    let mut added: Vec<(SurfaceCell, f32)> = Vec::new();
    // Returns `false` when the column is blocked by a wall/obstacle/trench so outward
    // lateral sweeps stop immediately instead of jumping across thin walls or railings.
    let mut try_emit = |x: f64, y: f64, gz: f32, stair_center: bool| -> bool {
        let cx = (x / res).floor() as i32;
        let cy = (y / res).floor() as i32;
        if has_obs_near(cx, cy, gz) {
            return true;
        }
        let clr = if stair_center {
            stair_center_clearance
        } else {
            metric.clearance_m
        };
        if has_trench_below(cx, cy, gz) || !metric.is_standable_with_clearance(cx, cy, gz, clr) {
            return false;
        }
        let cz = (f64::from(gz) / res - 0.5).floor() as i32;
        added.push((SurfaceCell::new(cx, cy, cz), gz));
        true
    };
    let mut emit_with_rays = |x: f64, y: f64, gz: f32, dirs: &[(f64, f64)], stair: bool| {
        if !try_emit(x, y, gz, stair) {
            return;
        }
        for &(dir_x, dir_y) in dirs {
            for step in 1..=lat_steps {
                let dist = f64::from(step) * 0.5 * res;
                if dist > MAX_LATERAL_HW + 1e-6 {
                    break;
                }
                let wx = x + dir_x * dist;
                let wy = y + dir_y * dist;
                if dist > BLIND_CENTER_HW + 1e-6 && !has_outward_floor(wx, wy, dir_x, dir_y, gz) {
                    break;
                }
                if !try_emit(wx, wy, gz, stair && dist <= BLIND_CENTER_HW + 1e-6) {
                    break;
                }
            }
        }
    };

    // Drop un-snapped crouched/underground poses on flat ground before emitting segments.
    // Sloped stair poses naturally have higher treads ahead in the 0.30..0.70 m ring.
    for k in 0..trajectory.len() {
        if !pose_witness[k] || on_stair_seg[k] {
            continue;
        }
        let [px, py, _] = trajectory[k];
        let cx = (px / res).floor() as i32;
        let cy = (py / res).floor() as i32;
        if !has_obs_near(cx, cy, pose_gz[k]) && is_under_ring_floor(cx, cy, pose_gz[k]) {
            pose_witness[k] = false;
        }
    }

    // 3. Emit safety-checked walked-corridor cells along consecutive trajectory segments.
    for k in 0..trajectory.len() {
        if pose_witness[k] {
            let [px, py, _] = trajectory[k];
            emit_with_rays(px, py, pose_gz[k], &POSE_DIRS, on_stair_seg[k]);
        }
        if k + 1 >= trajectory.len() || !(pose_witness[k] && pose_witness[k + 1]) {
            continue;
        }
        let a = trajectory[k];
        let b = trajectory[k + 1];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dxy = dx.hypot(dy);
        let dz = f64::from(pose_gz[k + 1] - pose_gz[k]);
        if dxy > 1.80 || dz.abs() > 1.25 || dz.abs() / dxy.max(0.20) > 0.85 {
            continue;
        }
        let seg_stair = on_stair_seg[k] || on_stair_seg[k + 1] || dz.abs() >= 0.08;
        let n_steps = ((dxy / (0.5 * res)).ceil() as usize).max(1);
        let (nx, ny) = if dxy > 1e-4 {
            (-dy / dxy, dx / dxy)
        } else {
            (1.0, 0.0)
        };
        let seg_dirs = [(-nx, -ny), (nx, ny)];
        for s in 0..=n_steps {
            let t = s as f64 / n_steps as f64;
            let x = a[0] + dx * t;
            let y = a[1] + dy * t;
            let gz = pose_gz[k] + (pose_gz[k + 1] - pose_gz[k]) * (t as f32);
            emit_with_rays(x, y, gz, &seg_dirs, seg_stair);
        }
    }

    if !added.is_empty() {
        inferred.extend_from_slice(&added);
        let deduped = dedup_inferred_metric(std::mem::take(inferred));
        *inferred = deduped;
    }
}

#[inline]
fn is_standable(cell: SurfaceCell, columns: &ColumnGrid<i32>, clearance_cells: i32) -> bool {
    let Some(levels) = columns.get(cell.x, cell.y) else {
        return true;
    };
    levels
        .iter()
        .copied()
        .find(|&z| z > cell.z)
        .map(|next| next - cell.z > clearance_cells)
        .unwrap_or(true)
}

pub(crate) fn neighbors(x: i32, y: i32) -> [(i32, i32); 4] {
    [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)]
}

#[cfg(test)]
pub(crate) fn squared_distance(a: SurfaceCell, b: SurfaceCell) -> i64 {
    let dx = i64::from(a.x) - i64::from(b.x);
    let dy = i64::from(a.y) - i64::from(b.y);
    let dz = i64::from(a.z) - i64::from(b.z);
    dx * dx + dy * dy + dz * dz
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reference_close_holes(
        columns: &ColumnGrid<i32>,
        known_free: &[SurfaceCell],
        by_z: &BTreeMap<i32, Vec<(i32, i32)>>,
        config: SurfaceConfig,
    ) -> Vec<SurfaceCell> {
        let passes = if config.closing_radius_cells > 0.0 {
            config.closing_radius_cells.ceil() as usize
        } else {
            config.closing_passes as usize
        };
        if passes == 0 || by_z.is_empty() {
            return Vec::new();
        }
        let known_free_set: FastHashSet<SurfaceCell> = known_free.iter().copied().collect();
        let mut inferred = Vec::new();
        for (&z, layer) in by_z {
            if layer.len() < 2 {
                continue;
            }
            let (mut min_x, mut max_x, mut min_y, mut max_y) =
                (i32::MAX, i32::MIN, i32::MAX, i32::MIN);
            for &(x, y) in layer {
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
            let pad = passes as i32;
            let gx0 = min_x - pad;
            let gy0 = min_y - pad;
            let w = (max_x - min_x + 1 + 2 * pad) as usize;
            let h = (max_y - min_y + 1 + 2 * pad) as usize;
            let n = w * h;
            let mut buf_a = vec![0u8; n];
            let mut orig_mask = vec![0u8; n];
            for &(x, y) in layer {
                let idx = (y - gy0) as usize * w + (x - gx0) as usize;
                buf_a[idx] = 1;
                orig_mask[idx] = 1;
            }
            let mut buf_b = vec![0u8; n];
            for _ in 0..passes {
                buf_b.copy_from_slice(&buf_a);
                for row in 0..h {
                    let row_off = row * w;
                    for col in 0..w {
                        let idx = row_off + col;
                        if buf_a[idx] != 0 {
                            if col > 0 {
                                buf_b[idx - 1] = 1;
                            }
                            if col + 1 < w {
                                buf_b[idx + 1] = 1;
                            }
                            if row > 0 {
                                buf_b[idx - w] = 1;
                            }
                            if row + 1 < h {
                                buf_b[idx + w] = 1;
                            }
                        }
                    }
                }
                std::mem::swap(&mut buf_a, &mut buf_b);
            }
            for _ in 0..passes {
                buf_b.fill(0);
                for row in 1..h.saturating_sub(1) {
                    let row_off = row * w;
                    for col in 1..w.saturating_sub(1) {
                        let idx = row_off + col;
                        if buf_a[idx] != 0
                            && buf_a[idx - 1] != 0
                            && buf_a[idx + 1] != 0
                            && buf_a[idx - w] != 0
                            && buf_a[idx + w] != 0
                        {
                            buf_b[idx] = 1;
                        }
                    }
                }
                std::mem::swap(&mut buf_a, &mut buf_b);
            }
            for row in 0..h {
                let y = gy0 + row as i32;
                for col in 0..w {
                    let idx = row * w + col;
                    if buf_a[idx] == 0 || orig_mask[idx] != 0 {
                        continue;
                    }
                    let x = gx0 + col as i32;
                    let candidate = SurfaceCell::new(x, y, z);
                    if known_free_set.contains(&candidate)
                        || !is_standable(candidate, columns, config.clearance_cells)
                    {
                        continue;
                    }
                    inferred.push(candidate);
                }
            }
        }
        inferred.sort_unstable();
        inferred.dedup();
        inferred
    }

    #[test]
    fn bit_packed_close_holes_matches_reference_across_word_boundaries_and_layers() {
        // Test widths straddling 64-bit word boundaries (1, 2, 62, 63, 64, 65, 127, 128, 129)
        // plus parallel multi-layer closing (> 2048 cells across 4 Z layers).
        for width in [3i32, 61, 62, 63, 64, 65, 127, 128, 129] {
            let mut occupied = Vec::new();
            for z in [0, 5, 10, 15] {
                for x in 0..width {
                    for y in 0..10 {
                        let hole = (x == width / 2 && y == 5)
                            || (x == 63 && y == 4)
                            || (x == 64 && y == 4)
                            || (x == width - 2 && y == 7);
                        if !hole {
                            occupied.push(SurfaceCell::new(x, y, z));
                        }
                    }
                }
            }
            occupied.sort_unstable();
            occupied.dedup();
            let columns = ColumnGrid::from_sorted_z(&occupied);
            let mut by_z: BTreeMap<i32, Vec<(i32, i32)>> = BTreeMap::new();
            for &c in &occupied {
                by_z.entry(c.z).or_default().push((c.x, c.y));
            }
            let known_free = [SurfaceCell::new(63, 4, 5)];
            for passes in [1u32, 2, 3] {
                let cfg = SurfaceConfig {
                    clearance_cells: 3,
                    closing_passes: passes,
                    closing_radius_cells: 0.0,
                };
                let got = close_holes(&columns, &known_free, &by_z, cfg);
                let expected = reference_close_holes(&columns, &known_free, &by_z, cfg);
                assert_eq!(got, expected, "width={width} passes={passes}");
            }
        }
    }

    // Verify 4-core SBC default cap, workstation default preservation, and env override clamping.
    #[test]
    fn close_thread_budget_caps() {
        assert_eq!(close_thread_budget(1, None), 1);
        assert_eq!(close_thread_budget(2, None), 2);
        assert_eq!(close_thread_budget(4, None), 2);
        assert_eq!(close_thread_budget(6, None), 6);
        assert_eq!(close_thread_budget(8, None), 8);
        assert_eq!(close_thread_budget(16, None), MAX_CLOSE_THREADS);

        assert_eq!(close_thread_budget(4, Some("1")), 1);
        assert_eq!(close_thread_budget(4, Some("4")), 4);
        assert_eq!(close_thread_budget(4, Some("0")), 1);
        assert_eq!(close_thread_budget(4, Some("99")), 4);
        assert_eq!(close_thread_budget(16, Some("12")), 12);
        assert_eq!(close_thread_budget(4, Some("invalid")), 2);
        assert_eq!(close_thread_budget(4, Some(" 3 ")), 3);
    }

    // Parallel X-word stripe extraction emits strictly sorted cells matching reference.
    #[test]
    fn column_stripe_extract_exact() {
        let mut occupied = Vec::new();
        for &(x0, y0) in &[(0, 0), (500, 120), (970, 210)] {
            for x in x0..x0 + 48 {
                for y in y0..y0 + 48 {
                    let hole = (x == x0 + 24 && y == y0 + 24)
                        || (x == x0 + 10 && (y == y0 + 20 || y == y0 + 21))
                        || (x == x0 + 31 && y == y0 + 12);
                    if !hole {
                        occupied.push(SurfaceCell::new(x, y, 0));
                    }
                }
            }
        }
        occupied.sort_unstable();
        occupied.dedup();
        let columns = ColumnGrid::from_sorted_z(&occupied);
        let layer: Vec<(i32, i32)> = occupied.iter().map(|c| (c.x, c.y)).collect();
        let mut by_z = BTreeMap::new();
        by_z.insert(0, layer.clone());
        let known_free = [SurfaceCell::new(24, 24, 0)];
        let known_free_set: FastHashSet<SurfaceCell> = known_free.iter().copied().collect();
        let cfg = SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 2,
            closing_radius_cells: 0.0,
        };

        let mut bufs = BitBuffers::new();
        let mut seq_out = Vec::new();
        close_layer(
            0,
            &layer,
            2,
            &columns,
            &known_free_set,
            3,
            1,
            &mut bufs,
            &mut seq_out,
        );
        let mut par_out = Vec::new();
        close_layer(
            0,
            &layer,
            2,
            &columns,
            &known_free_set,
            3,
            4,
            &mut bufs,
            &mut par_out,
        );
        let expected = reference_close_holes(&columns, &known_free, &by_z, cfg);
        let full = close_holes(&columns, &known_free, &by_z, cfg);

        assert!(!par_out.is_empty());
        assert!(seq_out.windows(2).all(|w| w[0] < w[1]));
        assert!(par_out.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(seq_out, expected);
        assert_eq!(par_out, expected);
        assert_eq!(full, expected);
    }

    // Cross-Z gap closing must ignore isolated floating specks, bridge supported stair gaps,
    // and never bridge over an observed trench floor below `base_z = min(z1, z2)`.
    #[test]
    fn cross_z_skips_isolated_specks() {
        let mut occupied = vec![
            // Isolated pair (0 neighbors on both endpoints): must NOT bridge.
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(2, 0, 1),
            // Supported stair gap (neighbors at x=9 and x=13): MUST bridge at x=11.
            SurfaceCell::new(9, 0, 0),
            SurfaceCell::new(10, 0, 0),
            SurfaceCell::new(12, 0, 1),
            SurfaceCell::new(13, 0, 1),
            // Supported raised banks over trench floor at (21, 0, 0): must NOT bridge.
            SurfaceCell::new(19, 0, 2),
            SurfaceCell::new(20, 0, 2),
            SurfaceCell::new(21, 0, 0),
            SurfaceCell::new(22, 0, 3),
            SurfaceCell::new(23, 0, 3),
        ];
        occupied.sort_unstable();
        let cfg = SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        let (sm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occupied,
            &[],
            cfg,
            Some(0.20),
            2,
            None,
            &[],
            0.0,
        );
        assert!(
            !sm.inferred.iter().any(|c| c.x == 1 && c.y == 0),
            "isolated 1-cell floating specks must not bridge"
        );
        assert!(
            sm.inferred.iter().any(|c| c.x == 11 && c.y == 0),
            "supported stair tread gap must bridge"
        );
        assert!(
            !sm.inferred.iter().any(|c| c.x == 21 && c.y == 0 && c.z >= 2),
            "trench floor below lower bank must never be bridged"
        );
    }

    // Anchored trajectory bridging fills a 2.5 m blind span between two observed floor
    // anchors while rejecting trenches, overhead blockers, and un-anchored void dead-ends.
    #[test]
    fn trajectory_bridges_blind_spans() {
        let res = 0.10_f64;
        let run_case = |extra_occ: &[(i32, i32, f32)], traj: &[[f64; 3]]| -> Vec<SurfaceCell> {
            let mut raw: Vec<(SurfaceCell, f32, f32)> = Vec::new();
            // Anchor floor A: x in [0.0..=1.5 m] (cx=0..=15), y in [0.0..=1.2 m] (cy=0..=12), z = 1.0 m.
            // Anchor floor B: x in [4.0..=5.5 m] (cx=40..=55), y in [0.0..=1.2 m], z = 1.0 m.
            // Blind span between anchors: x in (1.5..4.0 m) = 2.5 m wide.
            for cx in (0..=15).chain(40..=55) {
                for cy in 0..=12 {
                    let cz = (1.0_f64 / res - 0.5).floor() as i32;
                    raw.push((SurfaceCell::new(cx, cy, cz), 1.0_f32, 1.0_f32));
                }
            }
            for &(cx, cy, z) in extra_occ {
                let cz = (f64::from(z) / res - 0.5).floor() as i32;
                raw.push((SurfaceCell::new(cx, cy, cz), z, z));
            }
            raw.sort_unstable_by(|a, b| a.0.cmp(&b.0));
            raw.dedup_by_key(|item| item.0);
            let occ: Vec<SurfaceCell> = raw.iter().map(|r| r.0).collect();
            let occ_min_z: Vec<f32> = raw.iter().map(|r| r.1).collect();
            let occ_max_z: Vec<f32> = raw.iter().map(|r| r.2).collect();
            let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
            let metric = MetricOccupied {
                grid: &occ_grid,
                min_z: &occ_min_z,
                max_z: &occ_max_z,
                floor_z: &occ_max_z,
                clearance_m: 0.74,
                step_limit_m: 0.265,
                resolution: res as f32,
            };
            let cfg = SurfaceConfig {
                clearance_cells: 8,
                closing_passes: 2,
                closing_radius_cells: 2.0,
            };
            let (sm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
                &occ,
                &[],
                cfg,
                Some(res),
                3,
                Some(metric),
                traj,
                0.35,
            );
            sm.inferred
        };

        // (a) 2.5 m blind span between two observed floor anchors -> MUST bridge.
        let bridged_traj: Vec<[f64; 3]> = (0..=11)
            .map(|k| [0.5 + k as f64 * 0.45, 0.65, 1.35])
            .collect();
        let inf_a = run_case(&[], &bridged_traj);
        let mid_a = inf_a.iter().filter(|c| c.x == 27 && c.y == 6).count();
        assert!(mid_a >= 1, "2.5 m anchored blind span must bridge midpoint cx=27");

        // (b1) 0.45 m trench across the blind span (z = 0.55 m, drop = 0.45 in 0.30..0.74) -> REJECTED.
        let mut trench = Vec::new();
        for cx in 24..=31 {
            for cy in 0..=12 {
                trench.push((cx, cy, 0.55_f32));
            }
        }
        let inf_trench = run_case(&trench, &bridged_traj);
        assert!(
            !inf_trench.iter().any(|c| c.x == 27 && c.y == 6 && c.z >= 8),
            "blind span over 0.45 m trench must be rejected"
        );

        // (b2) Low overhead beam at z = 1.40 m (0.40 m clearance < 0.74 m) -> REJECTED.
        let mut beam = Vec::new();
        for cx in 24..=31 {
            for cy in 0..=12 {
                beam.push((cx, cy, 1.40_f32));
            }
        }
        let inf_beam = run_case(&beam, &bridged_traj);
        assert!(
            !inf_beam.iter().any(|c| c.x == 27 && c.y == 6),
            "blind span under 0.40 m overhead blocker must be rejected"
        );

        // (c) Un-anchored dead-end trajectory walking off floor A (y <= 1.3 m) into open void
        // along +Y (y = 0.65..3.80 m, zero observed floor at the far end) -> REJECTED.
        let dead_end_traj: Vec<[f64; 3]> = (0..=7)
            .map(|k| [0.75, 0.65 + k as f64 * 0.45, 1.35])
            .collect();
        let inf_dead = run_case(&[], &dead_end_traj);
        assert!(
            !inf_dead.iter().any(|c| c.x == 7 && c.y >= 28),
            "un-anchored dead-end void extrapolation must be rejected"
        );
    }

    // A 1.0 m deep, 1.0 m wide pit (exceeding robot clearance_m = 0.74 m) must NOT be bridged
    // by close_holes_metric even when closing_radius_m = 0.60 m (6 passes at 0.10 m).
    #[test]
    fn close_holes_rejects_deep_pit() {
        let res = 0.10_f64;
        let mut raw: Vec<(SurfaceCell, f32, f32)> = Vec::new();
        let z_upper = 2.0_f32;
        let z_pit = 1.0_f32; // 1.0 m deep (> 0.74 m clearance_m!)
        for cx in 0..30 {
            for cy in 0..30 {
                let in_pit = (10..20).contains(&cx) && (10..20).contains(&cy);
                let z = if in_pit { z_pit } else { z_upper };
                let cz = (f64::from(z) / res - 0.5).floor() as i32;
                raw.push((SurfaceCell::new(cx, cy, cz), z, z));
            }
        }
        raw.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        let occ: Vec<SurfaceCell> = raw.iter().map(|r| r.0).collect();
        let occ_z: Vec<f32> = raw.iter().map(|r| r.1).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 6,
            closing_radius_cells: 6.0,
        };
        let (sm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &[],
            0.0,
        );
        let bridged_over_pit = sm
            .inferred
            .iter()
            .filter(|c| (10..20).contains(&c.x) && (10..20).contains(&c.y) && c.z >= 15)
            .count();
        assert_eq!(
            bridged_over_pit, 0,
            "1.0 m deep, 1.0 m wide pit must never be bridged by close_holes_metric"
        );
    }

    // Trajectory walking 0.25 m from a 1.2 m open drop edge must NOT cantilever phantom floor
    // past the drop edge.
    #[test]
    fn trajectory_prior_no_drop_cantilever() {
        let res = 0.10_f64;
        let mut raw: Vec<(SurfaceCell, f32, f32)> = Vec::new();
        // Elevated platform: x in [0..4.0 m], y in [0..1.0 m] at z = 1.2 m.
        // Open drop past y >= 1.0 m (lower ground at z = 0.0 m).
        for cx in 0..40 {
            for cy in 0..25 {
                let z = if cy < 10 { 1.2_f32 } else { 0.0_f32 };
                let cz = (f64::from(z) / res - 0.5).floor() as i32;
                raw.push((SurfaceCell::new(cx, cy, cz), z, z));
            }
        }
        raw.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        let occ: Vec<SurfaceCell> = raw.iter().map(|r| r.0).collect();
        let occ_z: Vec<f32> = raw.iter().map(|r| r.1).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        // Walk parallel to the drop edge at y = 0.75 m (0.25 m inside y = 1.0 m drop).
        let traj: Vec<[f64; 3]> = (5..=35)
            .step_by(3)
            .map(|cx| [cx as f64 * res + 0.05, 0.75, 1.55])
            .collect();
        let (sm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.35,
        );
        let cantilevered = sm
            .inferred
            .iter()
            .filter(|c| c.y >= 10 && c.z >= 8)
            .count();
        assert_eq!(
            cantilevered, 0,
            "trajectory 0.25 m from 1.2 m open drop must not fabricate phantom ledge past y=1.0 m"
        );

        // Also test pure open-void cliff (zero points at y >= 10): must not cantilever either.
        let void_raw: Vec<(SurfaceCell, f32, f32)> = raw.into_iter().filter(|r| r.0.y < 10).collect();
        let vocc: Vec<SurfaceCell> = void_raw.iter().map(|r| r.0).collect();
        let vz: Vec<f32> = void_raw.iter().map(|r| r.1).collect();
        let vgrid = ColumnGrid::from_sorted_indexed(&vocc);
        let vmetric = MetricOccupied {
            grid: &vgrid,
            min_z: &vz,
            max_z: &vz,
            floor_z: &vz,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let (vsm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &vocc,
            &[],
            cfg,
            Some(res),
            3,
            Some(vmetric),
            &traj,
            0.35,
        );
        assert_eq!(
            vsm.inferred.iter().filter(|c| c.y >= 10).count(),
            0,
            "trajectory 0.25 m from open void cliff must not cantilever phantom floor"
        );
    }

    // Crouched/lying-down final pose (`pz ≈ floor_z`, `sensor_h = 0.40 m`) inside a carved
    // hole surrounded by real floor must heal at `floor_z` and never emit an underground cell.
    #[test]
    fn crouched_pose_no_underground_crater() {
        let res = 0.10_f64;
        let floor_z = -2.50_f32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=40 {
            for cy in 0..=20 {
                let wx = (cx as f64 + 0.5) * res;
                let wy = (cy as f64 + 0.5) * res;
                // Carve a 0.30 m radius crater around the crouched final pose `(3.05, 1.05)`.
                if (wx - 3.05).hypot(wy - 1.05) <= 0.30 {
                    continue;
                }
                let cz = (f64::from(floor_z) / res - 0.5).floor() as i32;
                raw.push((SurfaceCell::new(cx, cy, cz), floor_z));
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        // Standing walk at `floor_z + 0.40` ending with a single crouched/lying-down pose
        // at `floor_z`: `on_stair_seg` treats the abrupt 0.40 m drop as a sloped transition
        // and safely drops it (zero underground crater).
        let mut traj: Vec<[f64; 3]> = (0..6)
            .map(|k| [0.55 + k as f64 * 0.40, 1.05, f64::from(floor_z) + 0.40])
            .collect();
        traj.push([3.05, 1.05, f64::from(floor_z)]);
        let (_, _, single_inf_z) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.40,
        );
        let single_inf_z = single_inf_z.expect("metric mode returns inferred_z");
        let single_underground = single_inf_z.iter().filter(|&&z| z < floor_z - 0.15).count();
        assert_eq!(
            single_underground, 0,
            "crouched final pose must never emit underground cells below floor_z - 0.15"
        );

        // Low-slope crouch (`0.30 m` drop over `1.80 m`, slope 0.167 < 0.18 stair threshold)
        // over the 4-quadrant surrounded crater engages `is_under_ring_floor` upward snap and
        // heals `(30, 10)` at real floor height with zero underground cells.
        let gradual_traj: Vec<[f64; 3]> = vec![
            [0.15, 1.05, f64::from(floor_z) + 0.40],
            [0.45, 1.05, f64::from(floor_z) + 0.40],
            [0.75, 1.05, f64::from(floor_z) + 0.40],
            [1.05, 1.05, f64::from(floor_z) + 0.40],
            [1.25, 1.05, f64::from(floor_z) + 0.40],
            [2.15, 1.05, f64::from(floor_z) + 0.25],
            [3.05, 1.05, f64::from(floor_z) + 0.10],
        ];
        let (sm, _, inf_z) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &gradual_traj,
            0.40,
        );
        let inf_z = inf_z.expect("metric mode returns inferred_z");
        let underground = inf_z.iter().filter(|&&z| z < floor_z - 0.15).count();
        assert_eq!(
            underground, 0,
            "crouched poses must never emit underground cells below floor_z - 0.15"
        );
        let healed_center = sm
            .inferred
            .iter()
            .zip(inf_z.iter())
            .any(|(c, &z)| c.x == 30 && c.y == 10 && (z - floor_z).abs() <= 0.10);
        assert!(
            healed_center,
            "crouched pose crater center should heal at real floor height"
        );
    }

    // A 0.63 m drifted double-floor slab passes trajectory-prior (`under_count >= 4`) while
    // `close_holes_metric` still rejects `(0.60, 0.90)` drops (desks over a floor).
    #[test]
    fn double_floor_slab_traj_only() {
        let res = 0.10_f64;
        let z_hi = 1.00_f32;
        let z_lo = 0.37_f32; // drop = 0.63 m in (0.60, 0.90)
        let cz_hi = (f64::from(z_hi) / res - 0.5).floor() as i32;
        let cz_lo = (f64::from(z_lo) / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=30 {
            for cy in 0..=20 {
                raw.push((SurfaceCell::new(cx, cy, cz_lo), z_lo));
                let in_hole = (14..=16).contains(&cx) && (9..=11).contains(&cy);
                if !in_hole {
                    raw.push((SurfaceCell::new(cx, cy, cz_hi), z_hi));
                }
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        // Without trajectory: close_holes_metric must reject 0.63 m drop (desk over floor).
        let (sm_close, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &[],
            0.0,
        );
        assert!(
            !sm_close.inferred.iter().any(|c| c.x == 15 && c.y == 10 && c.z >= cz_hi - 1),
            "close_holes_metric must not bridge (0.60, 0.90) drop over lower floor"
        );
        // With walked trajectory: inject_trajectory_ground_prior bridges the continuing upper slab.
        let traj: Vec<[f64; 3]> = (0..=8)
            .map(|k| [0.55 + k as f64 * 0.25, 1.05, f64::from(z_hi) + 0.40])
            .collect();
        let (sm_traj, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.40,
        );
        assert!(
            sm_traj.inferred.iter().any(|c| c.x == 15 && c.y == 10 && c.z >= cz_hi - 1),
            "trajectory prior must heal continuing upper slab over 0.63 m drifted lower floor"
        );
    }

    // Poses sitting on observed floor must cast lateral rays to heal adjacent blind strips,
    // and closing_radius_cells > 0 with closing_passes == 0 must still enable trajectory prior.
    #[test]
    fn traj_lateral_heals_from_floor() {
        let res = 0.10_f64;
        let cz = (0.0_f64 / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=30 {
            for cy in 0..=16 {
                // 4-cell wide lateral blind strip (unclosable by 1 pass) beside observed y=0.55 m.
                let in_strip = (8..=22).contains(&cx) && (7..=10).contains(&cy);
                if !in_strip {
                    raw.push((SurfaceCell::new(cx, cy, cz), 0.0_f32));
                }
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 0,
            closing_radius_cells: 1.0,
        };
        let (sm_base, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &[],
            0.35,
        );
        assert!(!sm_base.inferred.iter().any(|c| c.x == 15 && c.y == 8));

        // Walk strictly over observed floor (cy=5, y=0.55 m) parallel to the blind strip.
        let traj: Vec<[f64; 3]> = (0..=8)
            .map(|k| [0.55 + k as f64 * 0.25, 0.55, 0.35])
            .collect();
        let (sm_traj, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.35,
        );
        assert!(
            sm_traj.inferred.contains(&SurfaceCell::new(15, 7, cz))
                && sm_traj.inferred.contains(&SurfaceCell::new(15, 8, cz)),
            "lateral rays from observed floor poses must heal adjacent blind strip"
        );
    }

    // bridge_cross_z_gaps_metric must reject a 0.50 m sheer box behind a 1-cell shadow on 0.10 m
    // while still bridging a valid 0.24 m stair step across the same shadow.
    #[test]
    fn cross_z_rejects_sheer_box() {
        let res = 0.10_f64;
        let run_gap = |high_z: f32| -> Vec<SurfaceCell> {
            let cz_lo = (0.0_f64 / res - 0.5).floor() as i32;
            let cz_hi = (f64::from(high_z) / res - 0.5).floor() as i32;
            let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
            for cx in 0..=18 {
                if cx == 11 {
                    continue;
                }
                let (cz, z) = if cx < 11 { (cz_lo, 0.0_f32) } else { (cz_hi, high_z) };
                for cy in 0..=6 {
                    raw.push((SurfaceCell::new(cx, cy, cz), z));
                }
            }
            raw.sort_unstable_by_key(|&(c, _)| c);
            let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
            let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
            let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
            let metric = MetricOccupied {
                grid: &occ_grid,
                min_z: &occ_z,
                max_z: &occ_z,
                floor_z: &occ_z,
                clearance_m: 0.74,
                step_limit_m: 0.265,
                resolution: res as f32,
            };
            let cfg = SurfaceConfig {
                clearance_cells: 8,
                closing_passes: 2,
                closing_radius_cells: 2.0,
            };
            extract_surfaces_from_sorted_metric_with_traj(
                &occ,
                &[],
                cfg,
                Some(res),
                3,
                Some(metric),
                &[],
                0.0,
            )
            .0
            .inferred
        };
        assert!(
            !run_gap(0.50).iter().any(|c| c.x == 11),
            "0.50 m sheer box behind 1-cell shadow must not bridge"
        );
        assert!(
            run_gap(0.24).iter().any(|c| c.x == 11 && c.y == 3),
            "0.24 m stair step behind 1-cell shadow should still bridge"
        );
    }

    // close_layer_metric_candidate must not stack an inferred 0.25 m floor on top of an
    // observed 0.00 m walkway while still closing genuine empty floor holes.
    #[test]
    fn close_holes_no_low_stack() {
        let res = 0.10_f64;
        let cz_lo = (0.00_f64 / res - 0.5).floor() as i32;
        let cz_hi = (0.25_f64 / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=20 {
            for cy in 0..=12 {
                if cx == 4 && cy == 6 {
                    continue; // genuine empty hole on raised platform
                }
                if (10..=11).contains(&cx) {
                    raw.push((SurfaceCell::new(cx, cy, cz_lo), 0.00_f32));
                } else {
                    raw.push((SurfaceCell::new(cx, cy, cz_hi), 0.25_f32));
                }
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        let (sm, _, _) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &[],
            0.0,
        );
        assert!(
            !sm.inferred.iter().any(|c| (10..=11).contains(&c.x) && c.y == 6),
            "must not stack inferred 0.25 m floor over observed 0.00 m walkway"
        );
        assert!(
            sm.inferred.contains(&SurfaceCell::new(4, 6, cz_hi)),
            "empty hole on 0.25 m platform should still close"
        );
    }

    // Walking past a 1-sided +0.27 m stairwell wall sill must keep injected floor at z=0.00
    // rather than snapping upward or rejecting the real floor as an underground crater.
    #[test]
    fn traj_wall_ledge_keeps_floor_z() {
        let res = 0.10_f64;
        let cz_fl = (0.00_f64 / res - 0.5).floor() as i32;
        let cz_sill = (0.27_f64 / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=24 {
            for cy in 0..=16 {
                // Blind strip along cy = 8..=10 where the robot walks beside a 1-sided sill at cy >= 12.
                if (8..=10).contains(&cy) && (8..=16).contains(&cx) {
                    continue;
                }
                if cy >= 12 {
                    raw.push((SurfaceCell::new(cx, cy, cz_sill), 0.27_f32));
                } else {
                    raw.push((SurfaceCell::new(cx, cy, cz_fl), 0.00_f32));
                }
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        let occ: Vec<SurfaceCell> = raw.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = raw.iter().map(|&(_, z)| z).collect();
        let occ_grid = ColumnGrid::from_sorted_indexed(&occ);
        let metric = MetricOccupied {
            grid: &occ_grid,
            min_z: &occ_z,
            max_z: &occ_z,
            floor_z: &occ_z,
            clearance_m: 0.74,
            step_limit_m: 0.265,
            resolution: res as f32,
        };
        let cfg = SurfaceConfig {
            clearance_cells: 8,
            closing_passes: 2,
            closing_radius_cells: 2.0,
        };
        let traj: Vec<[f64; 3]> = (4..=20)
            .step_by(2)
            .map(|cx| [cx as f64 * 0.10 + 0.05, 0.95, 0.38])
            .collect();
        let (sm, _, inf_z) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            &[],
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.38,
        );
        let inf_z = inf_z.expect("metric mode must return inferred elevations");
        let idx = sm
            .inferred
            .iter()
            .position(|c| c.x == 12 && c.y == 9)
            .expect("walked floor beside 1-sided wall sill must be injected");
        assert!(
            inf_z[idx].abs() < 0.08,
            "injected floor beside 1-sided +0.27 m sill must stay near 0.00 m, got {}",
            inf_z[idx]
        );
    }
}
