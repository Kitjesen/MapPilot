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
    extract_surfaces_from_sorted(&sorted, known_free, config).0
}

/// Extract surfaces from already sorted & deduplicated `occupied` cells and
/// return the reusable occupied `ColumnGrid<i32>` for downstream queries.
pub(crate) fn extract_surfaces_from_sorted(
    occupied_sorted: &[SurfaceCell],
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
) -> (SurfaceMap, ColumnGrid<i32>) {
    extract_surfaces_from_sorted_ex(occupied_sorted, known_free, config, None, 1)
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
    /// vertical clearance envelope `(cand_z_m - 0.05, cand_z_m + clearance_m)`.
    #[inline]
    pub(crate) fn is_standable_at(self, x: i32, y: i32, cand_z_m: f32) -> bool {
        let Some(levels) = self.grid.get(x, y) else {
            return true;
        };
        let lo_band = cand_z_m - 0.05;
        let hi_band = cand_z_m + self.clearance_m - 1e-4;
        for &(_, idx) in levels {
            let i = idx as usize;
            if self.max_z[i] > lo_band && self.min_z[i] < hi_band {
                return false;
            }
        }
        true
    }

}

/// Extract surfaces with optional metric resolution and step bound for bounded
/// cross-Z stair-tread gap bridging after 2D per-slice morphological closing.
pub(crate) fn extract_surfaces_from_sorted_ex(
    occupied_sorted: &[SurfaceCell],
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
) -> (SurfaceMap, ColumnGrid<i32>) {
    let (surface, columns, _) = extract_surfaces_from_sorted_metric(
        occupied_sorted,
        known_free,
        config,
        resolution,
        max_step_cells,
        None,
    );
    (surface, columns)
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

/// Extract surfaces using continuous metric headroom, Z-phase-invariant closing,
/// metric cross-Z stair bridging, and optional safety-gated walked-trajectory ground prior,
/// returning optional 1:1 `inferred_z` elevations aligned with `SurfaceMap::inferred`.
pub(crate) fn extract_surfaces_from_sorted_metric(
    occupied_sorted: &[SurfaceCell],
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
    metric_occ: Option<MetricOccupied<'_>>,
) -> (SurfaceMap, ColumnGrid<i32>, Option<Vec<f32>>) {
    extract_surfaces_from_sorted_metric_with_traj(
        occupied_sorted,
        known_free,
        config,
        resolution,
        max_step_cells,
        metric_occ,
        &[],
        0.0,
    )
}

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
        let mut inferred_pairs =
            close_holes_metric(m, &obs_cols, &observed_z, known_free, &by_phase, config);
        bridge_cross_z_gaps_metric(
            &observed,
            &observed_z,
            &obs_cols,
            &mut inferred_pairs,
            m,
            known_free,
            config,
            resolution,
            max_step_cells,
        );
        if !trajectory.is_empty() && config.closing_passes > 0 {
            inject_trajectory_ground_prior(
                &observed_z,
                &obs_cols,
                &mut inferred_pairs,
                m,
                known_free,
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
            let stripe_workers = row_workers.min(words_per_row);
            let words_per_stripe = words_per_row.div_ceil(stripe_workers);
            let parts: Vec<Vec<SurfaceCell>> = std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(stripe_workers);
                for tid in 0..stripe_workers {
                    let w0 = tid * words_per_stripe;
                    if w0 >= words_per_row {
                        break;
                    }
                    let w1 = (w0 + words_per_stripe).min(words_per_row);
                    handles.push(scope.spawn(move || {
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
                    }));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("close_layer extract worker panicked"))
                    .collect()
            });
            let total_added: usize = parts.iter().map(Vec::len).sum();
            inferred.reserve(total_added);
            for part in parts {
                inferred.extend_from_slice(&part);
            }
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
        let mut original = fast_set_with_capacity(layer.len());
        for &xy in layer {
            original.insert(xy);
        }
        let mut closed = original.clone();
        for _ in 0..passes {
            let mut next = closed.clone();
            for &(x, y) in &closed {
                for (nx, ny) in neighbors(x, y) {
                    next.insert((nx, ny));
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
            let candidate = SurfaceCell::new(x, y, z);
            if (!known_free_set.is_empty() && known_free_set.contains(&candidate))
                || !is_standable(candidate, columns, clearance_cells)
            {
                continue;
            }
            inferred.push(candidate);
        }
    }
}

fn close_holes(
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
    let budget = if total_cells >= PARALLEL_CLOSE_CELLS {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref()).max(1)
    } else {
        1
    };

    layers.sort_unstable_by(|a, b| b.1.len().cmp(&a.1.len()));

    let mut inferred = if budget <= 1 || layers.len() == 1 {
        let inner = if layers.len() == 1 { budget } else { 1 };
        let mut buffers = BitBuffers::new();
        let mut out = Vec::new();
        for &(z, layer) in &layers {
            close_layer(
                z,
                layer,
                passes,
                columns,
                &known_free_set,
                config.clearance_cells,
                inner,
                &mut buffers,
                &mut out,
            );
        }
        out
    } else {
        let threads = budget.min(layers.len());
        let layers_ref = &layers;
        let known_ref = &known_free_set;
        let clearance = config.clearance_cells;
        let parts: Vec<Vec<SurfaceCell>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for tid in 0..threads {
                handles.push(scope.spawn(move || {
                    let mut buffers = BitBuffers::new();
                    let mut out = Vec::new();
                    let mut idx = tid;
                    while idx < layers_ref.len() {
                        let (z, layer) = layers_ref[idx];
                        close_layer(
                            z,
                            layer,
                            passes,
                            columns,
                            known_ref,
                            clearance,
                            1,
                            &mut buffers,
                            &mut out,
                        );
                        idx += threads;
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("close_holes worker panicked"))
                .collect()
        });
        let total_out: usize = parts.iter().map(Vec::len).sum();
        let mut merged = Vec::with_capacity(total_out);
        for part in parts {
            merged.extend_from_slice(&part);
        }
        merged
    };

    if !inferred.windows(2).all(|w| w[0] < w[1]) {
        inferred.sort_unstable();
        inferred.dedup();
    }
    inferred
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
    let passes = if config.closing_radius_cells > 0.0 {
        config.closing_radius_cells.ceil() as usize
    } else {
        config.closing_passes as usize
    };
    if passes == 0 || observed.len() < 2 {
        return;
    }
    let max_gap_cells = if let Some(res) = resolution.filter(|r| r.is_finite() && *r > 0.0) {
        let by_empty = ((0.55 / res) + 1e-6).floor() as i32;
        let by_c2c = ((0.699 / res) - 1.0 + 1e-6).floor() as i32;
        // Two-sided closing of radius `passes` bridges up to `2 * passes` empty cells.
        let cap = (passes as i32).saturating_mul(2);
        by_empty.min(by_c2c).min(cap).max(0)
    } else {
        (passes as i32).saturating_mul(2).min(2)
    };
    if max_gap_cells <= 0 {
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
        for (nx, ny) in [
            (seed.x - 1, seed.y),
            (seed.x + 1, seed.y),
            (seed.x, seed.y - 1),
            (seed.x, seed.y + 1),
            (seed.x - 1, seed.y - 1),
            (seed.x - 1, seed.y + 1),
            (seed.x + 1, seed.y - 1),
            (seed.x + 1, seed.y + 1),
        ] {
            for src in [&obs_cols, &inf_cols] {
                if src
                    .get(nx, ny)
                    .is_some_and(|lvls| lvls.iter().any(|&nz| (nz - seed.z).abs() <= per_hop))
                {
                    return true;
                }
            }
        }
        false
    };

    let scan_slice = |slice: &[SurfaceCell]| -> Vec<SurfaceCell> {
        let mut local_bridged = Vec::new();
        let mut step_zs = Vec::with_capacity(max_gap_cells as usize);
        for &a in slice {
            let mut a_has_nb: Option<bool> = None;
            for (dx, dy) in [(1, 0), (0, 1)] {
                for gap in 1..=max_gap_cells {
                    let span = gap + 1;
                    let tx = a.x + dx * span;
                    let ty = a.y + dy * span;
                    let Some(targets) = obs_cols.get(tx, ty) else {
                        continue;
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
                            step_zs.push((mx, my, zk));
                            prev_z = zk;
                        }
                        if valid && (z2 - prev_z).abs() <= per_hop {
                            for &(mx, my, zk) in &step_zs {
                                local_bridged.push(SurfaceCell::new(mx, my, zk));
                            }
                        }
                    }
                }
            }
        }
        local_bridged
    };

    let threads = if observed.len() >= 131_072 {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref()).max(1)
    } else {
        1
    };

    let bridged = if threads <= 1 {
        scan_slice(observed)
    } else {
        let chunk = observed.len().div_ceil(threads);
        let scan_ref = &scan_slice;
        let parts: Vec<Vec<SurfaceCell>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for sl in observed.chunks(chunk) {
                handles.push(scope.spawn(move || scan_ref(sl)));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("bridge_cross_z_gaps worker panicked"))
                .collect()
        });
        let total: usize = parts.iter().map(Vec::len).sum();
        let mut out = Vec::with_capacity(total);
        for p in parts {
            out.extend_from_slice(&p);
        }
        out
    };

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
        // Multi-story & suspended-slab exemption:
        // (1) Lower-story floor (drop >= 1.80 m) beneath a closed lower-story ceiling
        //     within +-0.50 m (`oz + 1.80 <= ceil_z <= cand_z - 0.30`).
        // (2) Concrete floor-slab / stair-flight underside (0.30..1.80 m) or lower-story
        //     ceiling/floor continuing horizontally beneath observed upper floor (matching
        //     absolute height OR matching sloped-stair slab thickness within +-0.15 m).
        // Real pits/trenches/loading docks and open stairwell shafts satisfy neither.
        if drop >= 1.80 {
            let r_ceil = (0.50 / metric.resolution.max(0.05)).ceil().clamp(1.0, 5.0) as i32;
            let mut ceil_hits = 0usize;
            'ceil_scan: for dx in -r_ceil..=r_ceil {
                for dy in -r_ceil..=r_ceil {
                    let has_ceil = metric.grid.get(x + dx, y + dy).is_some_and(|m_lvls| {
                        m_lvls.iter().any(|&(_, midx)| {
                            let cz = metric.max_z[midx as usize];
                            cz >= oz + 1.80 && cz <= cand_z - 0.30
                        })
                    });
                    if has_ceil {
                        ceil_hits += 1;
                        if ceil_hits >= 2 {
                            break 'ceil_scan;
                        }
                    }
                }
            }
            if ceil_hits >= 2 {
                return false;
            }
        }
        let r_room = (0.40 / metric.resolution.max(0.05)).ceil().clamp(1.0, 4.0) as i32;
        let has_lower_room = (0.30..1.80).contains(&drop) && {
            let mut found = false;
            'room_scan: for dx in -r_room..=r_room {
                for dy in -r_room..=r_room {
                    if metric.grid.get(x + dx, y + dy).is_some_and(|m_lvls| {
                        m_lvls.iter().any(|&(_, midx)| {
                            let d = oz - metric.max_z[midx as usize];
                            (1.80..=4.50).contains(&d)
                        })
                    }) {
                        found = true;
                        break 'room_scan;
                    }
                }
            }
            found
        };
        // Thin suspended concrete slab underside (`0.30..0.60 m`) has open air directly
        // beneath `oz` (no solid wall/earth voxels in `[oz - 0.60, oz - 0.15]`), distinguishing
        // 2F/stair undersides from solid retaining walls, curbs, and ground-level pits.
        let is_suspended_underside = !has_lower_room
            && (0.30..=0.60).contains(&drop)
            && !metric.grid.get(x, y).is_some_and(|m_lvls| {
                m_lvls.iter().any(|&(_, midx)| {
                    metric.max_z[midx as usize] > oz - 0.60
                        && metric.min_z[midx as usize] < oz - 0.15
                })
            });
        // Single-story drops (`drop < 0.90 m`) with neither a lower story beneath `oz` nor
        // a thin suspended slab underside are real pits, trenches, docks, or retaining walls.
        // Deeper drops (`>= 0.90 m`, e.g. a switchback mid-landing 1.2–1.8 m above 1F with no
        // basement) fall through to the `under_count` check below: real pits end at the pit
        // walls (`under_count == 0`), whereas a lower story continues beneath observed upper floor.
        if drop < 0.90 && !has_lower_room && !is_suspended_underside {
            return true;
        }
        let min_under_cols = if has_lower_room { 1usize } else { 2usize };
        // Scale multi-story/slab probe in meters (~1.4 m for stories, ~0.50 m for thin slabs).
        let probe_m = if drop >= 0.55 { 1.4_f32 } else { 0.50_f32 };
        let r_scan = (probe_m / metric.resolution.max(0.05))
            .ceil()
            .clamp(3.0, 14.0) as i32;
        let upper_tol = if has_lower_room && drop < 0.65 {
            0.40_f32
        } else {
            0.25_f32
        };
        let mut under_count = 0usize;
        for dx in -r_scan..=r_scan {
            if r_scan > 4 && dx.abs() > 3 && (dx & 1) != 0 {
                continue;
            }
            for dy in -r_scan..=r_scan {
                if (dx == 0 && dy == 0) || (r_scan > 4 && dy.abs() > 3 && (dy & 1) != 0) {
                    continue;
                }
                let Some(n_lvls) = obs_cols.get(x + dx, y + dy) else {
                    continue;
                };
                let upper_z = n_lvls.iter().find_map(|&(_, nidx)| {
                    let uz = obs_z[nidx as usize];
                    ((uz - cand_z).abs() <= upper_tol).then_some(uz)
                });
                let Some(uz) = upper_z else {
                    continue;
                };
                let continues_under = metric.grid.get(x + dx, y + dy).is_some_and(|m_lvls| {
                    m_lvls.iter().any(|&(_, midx)| {
                        let mz = metric.max_z[midx as usize];
                        let fz = metric.floor_z[midx as usize];
                        let same_level = (mz - oz).abs() <= 0.20 || (fz - oz).abs() <= 0.20;
                        // Sloped stair undersides only match constant thickness when a real
                        // lower story exists below `oz` (never on ground-level retaining walls).
                        let same_thickness = has_lower_room
                            && drop < 0.65
                            && uz - mz >= 0.25
                            && ((uz - mz) - drop).abs() <= 0.15;
                        same_level || same_thickness
                    })
                });
                if continues_under {
                    under_count += 1;
                    if under_count >= min_under_cols {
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
    known_free_set: &FastHashSet<SurfaceCell>,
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
    if !known_free_set.is_empty() && known_free_set.contains(&cell) {
        return None;
    }
    // Check O(1) single-column standability before the 7x7 trench neighborhood scan.
    if !metric.is_standable_at(x, y, cand_z) {
        return None;
    }
    if has_trench_below_metric(x, y, cand_z, metric, obs_cols, obs_z) {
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
            |x, y| {
                raw_out.push(RawMetricCandidate {
                    x,
                    y,
                    approx_z,
                    layer_id,
                    phase,
                });
            },
        );
    } else {
        let mut original = fast_set_with_capacity(layer.len());
        for &xy in layer {
            original.insert(xy);
        }
        let mut closed = original.clone();
        for _ in 0..passes {
            let mut next = closed.clone();
            for &(x, y) in &closed {
                for (nx, ny) in neighbors(x, y) {
                    next.insert((nx, ny));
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
            raw_out.push(RawMetricCandidate {
                x,
                y,
                approx_z,
                layer_id,
                phase,
            });
        }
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
/// expensive neighbor ring & 7x7 trench verification.
fn close_holes_metric(
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
    known_free: &[SurfaceCell],
    by_phase: &[BTreeMap<i32, Vec<(i32, i32)>>; METRIC_CLOSE_PHASES],
    config: SurfaceConfig,
) -> Vec<(SurfaceCell, f32)> {
    let passes = if config.closing_radius_cells > 0.0 {
        config.closing_radius_cells.ceil() as usize
    } else {
        config.closing_passes as usize
    };
    if passes == 0 || by_phase.iter().all(BTreeMap::is_empty) {
        return Vec::new();
    }
    let known_free_set: FastHashSet<SurfaceCell> = if known_free.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(known_free.len());
        set.extend(known_free.iter().copied());
        set
    };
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
    let budget = if total_cells >= PARALLEL_CLOSE_CELLS {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref()).max(1)
    } else {
        1
    };
    layers.sort_unstable_by(|a, b| b.2.len().cmp(&a.2.len()));
    let bin_w = metric_close_bin_width(metric.resolution);

    // Stage 1: collect lightweight bit-packed 2D closing candidates across all phases.
    let mut raw_cands: Vec<RawMetricCandidate> = if budget <= 1 || layers.len() == 1 {
        let inner = if layers.len() == 1 { budget } else { 1 };
        let mut buffers = BitBuffers::new();
        let mut out = Vec::new();
        for &(layer_id, phase, layer) in &layers {
            collect_layer_metric_candidates(
                layer_id,
                phase,
                bin_w,
                layer,
                passes,
                inner,
                &mut buffers,
                &mut out,
            );
        }
        out
    } else {
        let threads = budget.min(layers.len());
        let layers_ref = &layers;
        let parts: Vec<Vec<RawMetricCandidate>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for tid in 0..threads {
                handles.push(scope.spawn(move || {
                    let mut buffers = BitBuffers::new();
                    let mut out = Vec::new();
                    let mut idx = tid;
                    while idx < layers_ref.len() {
                        let (layer_id, phase, layer) = layers_ref[idx];
                        collect_layer_metric_candidates(
                            layer_id,
                            phase,
                            bin_w,
                            layer,
                            passes,
                            1,
                            &mut buffers,
                            &mut out,
                        );
                        idx += threads;
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("close_holes_metric collect worker panicked"))
                .collect()
        });
        let total_out: usize = parts.iter().map(Vec::len).sum();
        let mut merged = Vec::with_capacity(total_out);
        for part in parts {
            merged.extend_from_slice(&part);
        }
        merged
    };
    if raw_cands.is_empty() {
        return Vec::new();
    }

    // Stage 2: deduplicate `(x, y, approx_z)` across the 4 overlapping phases BEFORE
    // running ring neighbor elevation lookup, standability, and 7x7 trench checks.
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
    let verified = if budget <= 1 || unique_cands.len() < 4096 {
        let mut out = Vec::with_capacity(unique_cands.len());
        for c in &unique_cands {
            if let Some(pair) = close_layer_metric_candidate(
                c.x,
                c.y,
                c.layer_id,
                c.phase,
                pad,
                metric,
                obs_cols,
                obs_z,
                &known_free_set,
            ) {
                out.push(pair);
            }
        }
        out
    } else {
        let threads = budget.min(unique_cands.len() / 1024).max(1);
        let chunk = unique_cands.len().div_ceil(threads);
        let known_ref = &known_free_set;
        let parts: Vec<Vec<(SurfaceCell, f32)>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for sl in unique_cands.chunks(chunk) {
                handles.push(scope.spawn(move || {
                    let mut out = Vec::with_capacity(sl.len());
                    for c in sl {
                        if let Some(pair) = close_layer_metric_candidate(
                            c.x,
                            c.y,
                            c.layer_id,
                            c.phase,
                            pad,
                            metric,
                            obs_cols,
                            obs_z,
                            known_ref,
                        ) {
                            out.push(pair);
                        }
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("close_holes_metric verify worker panicked"))
                .collect()
        });
        let total: usize = parts.iter().map(Vec::len).sum();
        let mut merged = Vec::with_capacity(total);
        for part in parts {
            merged.extend_from_slice(&part);
        }
        merged
    };

    dedup_inferred_metric(verified)
}

#[allow(clippy::too_many_arguments)]
fn bridge_cross_z_gaps_metric(
    observed: &[SurfaceCell],
    observed_z: &[f32],
    obs_cols: &ColumnGrid<(i32, u32)>,
    inferred: &mut Vec<(SurfaceCell, f32)>,
    metric: MetricOccupied<'_>,
    known_free: &[SurfaceCell],
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
) {
    let passes = if config.closing_radius_cells > 0.0 {
        config.closing_radius_cells.ceil() as usize
    } else {
        config.closing_passes as usize
    };
    if passes == 0 || observed.len() < 2 {
        return;
    }
    let res = resolution
        .filter(|r| r.is_finite() && *r > 0.0)
        .unwrap_or(f64::from(metric.resolution));
    let by_empty = ((0.55 / res) + 1e-6).floor() as i32;
    let by_c2c = ((0.699 / res) - 1.0 + 1e-6).floor() as i32;
    let cap = (passes as i32).saturating_mul(2);
    let max_gap_cells = by_empty.min(by_c2c).min(cap).max(0);
    if max_gap_cells <= 0 {
        return;
    }

    let per_hop_m = if metric.step_limit_m > 0.0 {
        metric.step_limit_m
    } else {
        max_step_cells.clamp(1, 3) as f32 * metric.resolution
    };
    let known_free_set: FastHashSet<SurfaceCell> = if known_free.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(known_free.len());
        set.extend(known_free.iter().copied());
        set
    };
    let inf_cells: Vec<SurfaceCell> = inferred.iter().map(|&(c, _)| c).collect();
    let inf_cols = if inf_cells.is_empty() {
        ColumnGrid::Empty
    } else {
        ColumnGrid::from_sorted_indexed(&inf_cells)
    };
    let has_existing_near = |x: i32, y: i32, z_m: f32| -> bool {
        obs_cols.get(x, y).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(_, idx)| (observed_z[idx as usize] - z_m).abs() <= 0.25)
        }) || inf_cols.get(x, y).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(_, idx)| (inferred[idx as usize].1 - z_m).abs() <= 0.15)
        })
    };
    let has_neighbor = |seed: SurfaceCell, seed_z: f32| -> bool {
        for (nx, ny) in [
            (seed.x - 1, seed.y),
            (seed.x + 1, seed.y),
            (seed.x, seed.y - 1),
            (seed.x, seed.y + 1),
            (seed.x - 1, seed.y - 1),
            (seed.x - 1, seed.y + 1),
            (seed.x + 1, seed.y - 1),
            (seed.x + 1, seed.y + 1),
        ] {
            if obs_cols.get(nx, ny).is_some_and(|lvls| {
                lvls.iter()
                    .any(|&(_, idx)| (observed_z[idx as usize] - seed_z).abs() <= per_hop_m + 1e-4)
            }) {
                return true;
            }
            if inf_cols.get(nx, ny).is_some_and(|lvls| {
                lvls.iter()
                    .any(|&(_, idx)| (inferred[idx as usize].1 - seed_z).abs() <= per_hop_m + 1e-4)
            }) {
                return true;
            }
        }
        false
    };

    let scan_range = |start: usize, end: usize| -> Vec<(SurfaceCell, f32)> {
        let mut local_bridged = Vec::new();
        let mut step_zs = Vec::with_capacity(max_gap_cells as usize);
        for idx in start..end {
            let a = observed[idx];
            let z1 = observed_z[idx];
            let mut a_has_nb: Option<bool> = None;
            for (dx, dy) in [(1, 0), (0, 1)] {
                for gap in 1..=max_gap_cells {
                    let span = gap + 1;
                    let tx = a.x + dx * span;
                    let ty = a.y + dy * span;
                    let Some(targets) = obs_cols.get(tx, ty) else {
                        continue;
                    };
                    let max_dz_m = (per_hop_m * span as f32).min(0.65) + 1e-4;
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
                                || (!known_free_set.is_empty() && known_free_set.contains(&cand))
                                || !metric.is_standable_at(mx, my, z_k_m)
                                || has_trench_below_metric(
                                    mx, my, base_z_m, metric, obs_cols, observed_z,
                                )
                            {
                                valid = false;
                                break;
                            }
                            step_zs.push((cand, z_k_m));
                        }
                        if valid {
                            local_bridged.extend_from_slice(&step_zs);
                        }
                    }
                }
            }
        }
        local_bridged
    };

    let threads = if observed.len() >= 131_072 {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref()).max(1)
    } else {
        1
    };

    let bridged = if threads <= 1 {
        scan_range(0, observed.len())
    } else {
        let chunk = observed.len().div_ceil(threads);
        let scan_ref = &scan_range;
        let parts: Vec<Vec<(SurfaceCell, f32)>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for t in 0..threads {
                let s = t * chunk;
                if s >= observed.len() {
                    break;
                }
                let e = (s + chunk).min(observed.len());
                handles.push(scope.spawn(move || scan_ref(s, e)));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("bridge_cross_z_gaps_metric worker panicked"))
                .collect()
        });
        let total: usize = parts.iter().map(Vec::len).sum();
        let mut out = Vec::with_capacity(total);
        for p in parts {
            out.extend_from_slice(&p);
        }
        out
    };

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
    known_free: &[SurfaceCell],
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

    // 2. Anchor each pose's ground Z to nearby measured support when present.
    let mut pose_gz = Vec::with_capacity(trajectory.len());
    let mut pose_witness = Vec::with_capacity(trajectory.len());
    for &[px, py, pz] in trajectory {
        let cx0 = (px / res).floor() as i32;
        let cy0 = (py / res).floor() as i32;
        let est_gz = pz as f32 - sensor_h;
        let mut best_diff = 0.25_f32;
        let mut snapped = est_gz;
        for dx in -r_probe..=r_probe {
            for dy in -r_probe..=r_probe {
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
        let mut has_witness = best_diff < 0.25;
        if !has_witness {
            'witness: for dx in -r_witness..=r_witness {
                for dy in -r_witness..=r_witness {
                    let Some(lvls) = obs_cols.get(cx0 + dx, cy0 + dy) else {
                        continue;
                    };
                    if lvls
                        .iter()
                        .any(|&(_, oidx)| (observed_z[oidx as usize] - snapped).abs() <= 0.45)
                    {
                        has_witness = true;
                        break 'witness;
                    }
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

    let known_free_set: FastHashSet<SurfaceCell> = if known_free.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(known_free.len());
        set.extend(known_free.iter().copied());
        set
    };
    let has_obs_near = |cx: i32, cy: i32, gz: f32| -> bool {
        obs_cols
            .get(cx, cy)
            .is_some_and(|lvls| lvls.iter().any(|&(_, oidx)| (observed_z[oidx as usize] - gz).abs() <= 0.16))
    };
    let has_trench_below = |cx: i32, cy: i32, gz: f32| -> bool {
        has_trench_below_metric(cx, cy, gz, metric, obs_cols, observed_z)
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
                    let is_tall_wall = metric.grid.get(cx, cy).is_some_and(|m_lvls| {
                        m_lvls
                            .iter()
                            .any(|&(_, midx)| metric.max_z[midx as usize] >= gz + 0.50)
                    });
                    return is_tall_wall;
                }
                return false;
            }
        }
        false
    };

    let mut added: Vec<(SurfaceCell, f32)> = Vec::new();
    // Returns `false` when the column is blocked by a wall/obstacle/trench so outward
    // lateral sweeps stop immediately instead of jumping across thin walls or railings.
    let mut try_emit = |x: f64, y: f64, gz: f32| -> bool {
        let cx = (x / res).floor() as i32;
        let cy = (y / res).floor() as i32;
        if has_trench_below(cx, cy, gz) || !metric.is_standable_at(cx, cy, gz) {
            return false;
        }
        let cz = (f64::from(gz) / res - 0.5).floor() as i32;
        let cell = SurfaceCell::new(cx, cy, cz);
        if !has_obs_near(cx, cy, gz)
            && (known_free_set.is_empty() || !known_free_set.contains(&cell))
        {
            added.push((cell, gz));
        }
        true
    };

    // 3. Emit safety-checked walked-corridor cells along consecutive trajectory segments.
    for k in 0..trajectory.len() {
        if pose_witness[k] {
            let [px, py, _] = trajectory[k];
            let gz = pose_gz[k];
            if try_emit(px, py, gz) {
                for &(dx, dy) in &[
                    (1.0, 0.0),
                    (-1.0, 0.0),
                    (0.0, 1.0),
                    (0.0, -1.0),
                    (0.7071, 0.7071),
                    (0.7071, -0.7071),
                    (-0.7071, 0.7071),
                    (-0.7071, -0.7071),
                ] {
                    for step in 1..=lat_steps {
                        let dist = f64::from(step) * 0.5 * res;
                        if dist > MAX_LATERAL_HW + 1e-6 {
                            break;
                        }
                        let wx = px + dx * dist;
                        let wy = py + dy * dist;
                        if dist > BLIND_CENTER_HW + 1e-6
                            && !has_outward_floor(wx, wy, dx, dy, gz)
                        {
                            break;
                        }
                        if !try_emit(wx, wy, gz) {
                            break;
                        }
                    }
                }
            }
        }
        if k + 1 >= trajectory.len() {
            continue;
        }
        if !(pose_witness[k] && pose_witness[k + 1]) {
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
        let n_steps = ((dxy / (0.5 * res)).ceil() as usize).max(1);
        let (nx, ny) = if dxy > 1e-4 {
            (-dy / dxy, dx / dxy)
        } else {
            (1.0, 0.0)
        };
        for s in 0..=n_steps {
            let t = s as f64 / n_steps as f64;
            let x = a[0] + dx * t;
            let y = a[1] + dy * t;
            let gz = pose_gz[k] + (pose_gz[k + 1] - pose_gz[k]) * (t as f32);
            if !try_emit(x, y, gz) {
                continue;
            }
            for &side in &[-1.0_f64, 1.0_f64] {
                let dir_x = nx * side;
                let dir_y = ny * side;
                for li in 1..=lat_steps {
                    let lat = f64::from(li) * 0.5 * res;
                    if lat > MAX_LATERAL_HW + 1e-6 {
                        break;
                    }
                    let wx = x + dir_x * lat;
                    let wy = y + dir_y * lat;
                    if lat > BLIND_CENTER_HW + 1e-6
                        && !has_outward_floor(wx, wy, dir_x, dir_y, gz)
                    {
                        break;
                    }
                    if !try_emit(wx, wy, gz) {
                        break;
                    }
                }
            }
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
        let (sm, _) = extract_surfaces_from_sorted_ex(&occupied, &[], cfg, Some(0.20), 2);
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
        let (sm, _, _) =
            extract_surfaces_from_sorted_metric(&occ, &[], cfg, Some(res), 3, Some(metric));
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

}
