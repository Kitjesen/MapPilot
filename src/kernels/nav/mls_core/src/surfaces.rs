use std::collections::BTreeMap;

use crate::fast_grid::{parallel_collect, parallel_map_workers, ColumnGrid};
use crate::{SurfaceCell, SurfaceConfig, SurfaceMap};

const MAX_LAYER_GRID_AREA: i64 = 64_000_000;
const PARALLEL_CLOSE_CELLS: usize = 8_192;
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

fn run_layer_pool<L, Out, F>(layers: &[L], budget: usize, process: F) -> Vec<Out>
where
    L: Sync,
    Out: Send,
    F: Fn(&L, &mut BitBuffers, &mut Vec<Out>) + Sync,
{
    let workers = budget.min(layers.len()).max(1);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let next_ref = &next;
    let proc_ref = &process;
    parallel_collect(workers, |_, _| {
        let mut buffers = BitBuffers::new();
        let mut out = Vec::new();
        loop {
            let i = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if i >= layers.len() {
                break;
            }
            proc_ref(&layers[i], &mut buffers, &mut out);
        }
        out
    })
}

fn run_range_pool<Out, F>(len: usize, threads: usize, scan: F) -> Vec<Out>
where
    Out: Send,
    F: Fn(usize, usize) -> Vec<Out> + Sync,
{
    if len == 0 {
        return Vec::new();
    }
    let workers = threads.min(len).max(1);
    if workers <= 1 {
        return scan(0, len);
    }
    let num_chunks = (workers * 4).min(len.div_ceil(256)).max(workers);
    let chunk = len.div_ceil(num_chunks);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let next_ref = &next;
    let scan_ref = &scan;
    parallel_collect(workers, |_, _| {
        let mut out = Vec::new();
        loop {
            let cid = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if cid >= num_chunks {
                break;
            }
            let start = cid * chunk;
            if start >= len {
                break;
            }
            out.extend(scan_ref(start, (start + chunk).min(len)));
        }
        out
    })
}

/// Extract observed surfaces and inferred cells using the DimOS surface rules.
pub fn extract_surfaces(occupied: &[SurfaceCell], config: SurfaceConfig) -> SurfaceMap {
    let mut sorted = occupied.to_vec();
    sorted.sort_unstable();
    sorted.dedup();
    extract_surfaces_from_sorted_metric_with_traj(&sorted, config, None, 1, None, &[], 0.0).0
}

/// Compatibility wrapper for `traversability_rt` (which passes `&[]` for `_known_free`).
pub fn extract_surfaces_with_free(
    occupied: &[SurfaceCell],
    _known_free: &[SurfaceCell],
    config: SurfaceConfig,
) -> SurfaceMap {
    extract_surfaces(occupied, config)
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
    let mut z_min = f32::INFINITY;
    let mut z_max = f32::NEG_INFINITY;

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
                    z_min = z_min.min(zm);
                    z_max = z_max.max(zm);
                } else {
                    by_z.entry(z).or_default().push((cx, cy));
                }
            }
        }
        i = j;
    }
    // `occupied_sorted` is already in strict `(x, y, z)` order, so `observed` is already sorted.
    let obs_cols = ColumnGrid::from_sorted_indexed(&observed);
    let mut inferred_pairs = if let Some(m) = metric_occ {
        close_holes_metric_from_obs(m, &obs_cols, &observed, &observed_z, z_min, z_max, config)
    } else {
        close_holes(&columns, &by_z, config)
    };
    bridge_cross_z_gaps(
        &observed,
        &obs_cols,
        &mut inferred_pairs,
        &columns,
        metric_occ.map(|m| (m, observed_z.as_slice())),
        config,
        resolution,
        max_step_cells,
    );
    if let Some(m) = metric_occ {
        if !trajectory.is_empty() {
            inject_trajectory_ground_prior(
                &observed_z, &obs_cols, &mut inferred_pairs, m, trajectory, support_height_hint_m,
            );
        }
        let (inferred, inferred_z): (Vec<_>, Vec<_>) = inferred_pairs.into_iter().unzip();
        (SurfaceMap { observed, inferred }, columns, Some(inferred_z))
    } else {
        let inferred = inferred_pairs.into_iter().map(|(c, _)| c).collect();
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
        Self { buf_a: Vec::new(), buf_b: Vec::new(), orig_mask: Vec::new() }
    }

    fn reset(&mut self, n: usize) {
        self.buf_a.clear();
        self.buf_a.resize(n, 0);
        self.orig_mask.clear();
        self.orig_mask.resize(n, 0);
        self.buf_b.resize(n, 0);
    }
}

#[inline(always)]
fn word_neighbors(src: &[u64], row_off: usize, wi: usize, words_per_row: usize) -> (u64, u64, u64) {
    let cur = src[row_off + wi];
    let left = (cur << 1) | if wi > 0 { src[row_off + wi - 1] >> 63 } else { 0 };
    let right = (cur >> 1) | if wi + 1 < words_per_row { src[row_off + wi + 1] << 63 } else { 0 };
    (cur, left, right)
}

#[inline]
fn any_z_near(
    cols: &ColumnGrid<(i32, u32)>,
    x: i32,
    y: i32,
    target: f32,
    tol: f32,
    z_at: impl Fn(usize) -> f32,
) -> bool {
    cols.get(x, y)
        .is_some_and(|lvls| lvls.iter().any(|&(_, idx)| (z_at(idx as usize) - target).abs() <= tol))
}

#[inline]
fn any_surface_near(
    cols: &ColumnGrid<(i32, u32)>,
    zs: &[f32],
    x: i32,
    y: i32,
    target: f32,
    tol: f32,
) -> bool {
    any_z_near(cols, x, y, target, tol, |i| zs[i])
}

#[allow(clippy::too_many_arguments)]
fn nearest_obs_z(
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
    cx0: i32,
    cy0: i32,
    radius: i32,
    ref_z: f32,
    max_diff: f32,
    tie_by_dist: bool,
) -> Option<f32> {
    let mut best: Option<(f32, i32, f32)> = None;
    for dy in -radius..=radius {
        for dx in -radius..=radius {
            let Some(lvls) = obs_cols.get(cx0 + dx, cy0 + dy) else {
                continue;
            };
            let d2 = dx * dx + dy * dy;
            for &(_, oidx) in lvls {
                let oz = obs_z[oidx as usize];
                let diff = (oz - ref_z).abs();
                let in_band = if tie_by_dist { diff <= max_diff } else { diff < max_diff };
                if !in_band {
                    continue;
                }
                let better = match best {
                    None => true,
                    Some((bd, bd2, _)) if tie_by_dist => {
                        diff + 1e-4 < bd || ((diff - bd).abs() <= 1e-4 && d2 < bd2)
                    }
                    Some((bd, _, _)) => diff < bd,
                };
                if better {
                    best = Some((diff, d2, oz));
                }
            }
        }
    }
    best.map(|(_, _, z)| z)
}

/// Core bit-packed 2D 4-connected morphological closing returning grid dimensions
/// `(gx0, gy0, w, h, words_per_row)` with closed mask left in `buffers.buf_a`.
fn close_2d_layer_bitmap(
    layer: &[(i32, i32)],
    passes: usize,
    buffers: &mut BitBuffers,
) -> Option<(i32, i32, usize, usize, usize)> {
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (i32::MAX, i32::MIN, i32::MAX, i32::MIN);
    for &(x, y) in layer {
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    let pad = passes as i32;
    let (gx0, gy0) = (min_x - pad, min_y - pad);
    let span_x = i64::from(max_x) - i64::from(min_x) + 1 + 2 * i64::from(pad);
    let span_y = i64::from(max_y) - i64::from(min_y) + 1 + 2 * i64::from(pad);
    let area = span_x.saturating_mul(span_y);
    if area <= 0 || area > MAX_LAYER_GRID_AREA {
        return None;
    }

    let (w, h) = (span_x as usize, span_y as usize);
    let words_per_row = w.div_ceil(64);
    let last_word_mask = if w % 64 == 0 { u64::MAX } else { (1u64 << (w % 64)) - 1 };
    buffers.reset(h * words_per_row);
    for &(x, y) in layer {
        let (row, col) = ((y - gy0) as usize, (x - gx0) as usize);
        let (wi, bit) = (row * words_per_row + (col >> 6), 1u64 << (col & 63));
        buffers.buf_a[wi] |= bit;
        buffers.orig_mask[wi] |= bit;
    }

    for _ in 0..passes {
        let src = buffers.buf_a.as_slice();
        let dst = buffers.buf_b.as_mut_slice();
        for row in 0..h {
            let row_off = row * words_per_row;
            let (has_up, has_down) = (row > 0, row + 1 < h);
            for wi in 0..words_per_row {
                let (cur, from_left, from_right) = word_neighbors(src, row_off, wi, words_per_row);
                let from_up = if has_up { src[row_off - words_per_row + wi] } else { 0 };
                let from_down = if has_down { src[row_off + words_per_row + wi] } else { 0 };
                let mut v = cur | from_left | from_right | from_up | from_down;
                if wi + 1 == words_per_row {
                    v &= last_word_mask;
                }
                dst[row_off + wi] = v;
            }
        }
        std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
    }

    for _ in 0..passes {
        if h > 0 {
            buffers.buf_b[..words_per_row].fill(0);
            if h > 1 {
                let last_row = (h - 1) * words_per_row;
                buffers.buf_b[last_row..last_row + words_per_row].fill(0);
            }
        }
        let src = buffers.buf_a.as_slice();
        let dst = buffers.buf_b.as_mut_slice();
        for row in 1..h.saturating_sub(1) {
            let row_off = row * words_per_row;
            for wi in 0..words_per_row {
                let (cur, from_left, from_right) = word_neighbors(src, row_off, wi, words_per_row);
                dst[row_off + wi] = cur
                    & from_left
                    & from_right
                    & src[row_off - words_per_row + wi]
                    & src[row_off + words_per_row + wi];
            }
        }
        std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
    }
    Some((gx0, gy0, w, h, words_per_row))
}

/// Run bit-packed 2D 4-connected morphological closing (`passes` dilations + `passes` erosions)
/// on `layer` and emit newly closed `(x, y)` coordinates in strict lexicographic order.
fn close_2d_layer(
    layer: &[(i32, i32)],
    passes: usize,
    buffers: &mut BitBuffers,
    mut emit: impl FnMut(i32, i32),
) {
    let Some((gx0, gy0, _w, h, words_per_row)) = close_2d_layer_bitmap(layer, passes, buffers) else {
        return;
    };

    let mut active_rows: Vec<(usize, u64)> = Vec::new();
    for wi in 0..words_per_row {
        let col_base = wi << 6;
        active_rows.clear();
        let mut col_union = 0u64;
        let mut idx = wi;
        for row in 0..h {
            let diff = buffers.buf_a[idx] & !buffers.orig_mask[idx];
            if diff != 0 {
                col_union |= diff;
                active_rows.push((row, diff));
            }
            idx += words_per_row;
        }
        if col_union == 0 {
            continue;
        }
        let mut bits = col_union;
        while bits != 0 {
            let b = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let bit_mask = 1u64 << b;
            let x = gx0 + (col_base + b) as i32;
            for &(row, diff) in &active_rows {
                if (diff & bit_mask) != 0 {
                    emit(x, gy0 + row as i32);
                }
            }
        }
    }
}

/// Sequential row-major emission variant of [`close_2d_layer`] for callers that sort
/// emitted candidates in Stage 2 (100% L1-sequential word scan, zero strided column reads).
fn close_2d_layer_row_major(
    layer: &[(i32, i32)],
    passes: usize,
    buffers: &mut BitBuffers,
    mut emit: impl FnMut(i32, i32),
) {
    let Some((gx0, gy0, _w, h, words_per_row)) = close_2d_layer_bitmap(layer, passes, buffers) else {
        return;
    };
    for row in 0..h {
        let row_off = row * words_per_row;
        let y = gy0 + row as i32;
        for wi in 0..words_per_row {
            let mut diff = buffers.buf_a[row_off + wi] & !buffers.orig_mask[row_off + wi];
            if diff == 0 {
                continue;
            }
            let x_base = gx0 + (wi << 6) as i32;
            while diff != 0 {
                let b = diff.trailing_zeros() as i32;
                diff &= diff - 1;
                emit(x_base + b, y);
            }
        }
    }
}

fn close_holes(
    columns: &ColumnGrid<i32>,
    by_z: &BTreeMap<i32, Vec<(i32, i32)>>,
    config: SurfaceConfig,
) -> Vec<(SurfaceCell, f32)> {
    let passes = config.effective_closing_passes();
    if passes == 0 || by_z.is_empty() {
        return Vec::new();
    }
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

    let mut inferred = run_layer_pool(&layers, budget, |&(z, layer), buffers, out| {
        close_2d_layer(layer, passes, buffers, |x, y| {
            let candidate = SurfaceCell::new(x, y, z);
            if is_standable(candidate, columns, config.clearance_cells) {
                out.push((candidate, 0.0));
            }
        });
    });

    if !inferred.windows(2).all(|w| w[0].0 < w[1].0) {
        inferred.sort_unstable_by_key(|&(c, _)| c);
        inferred.dedup_by_key(|p| p.0);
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
    let passes = config.effective_closing_passes();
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

/// Bridge 1-2 cell unobserved stair-tread gaps across distinct Z slices along cardinal XY axes.
///
/// Unified for both integer-voxel (`metric_ctx == None`) and continuous metric PCD modes.
/// Caps bridged gaps to `<= 0.55 m` empty span and `< 0.70 m` center-to-center so large voids
/// remain rejected, and verifies every interpolated tread has clear headroom and no trench below.
#[allow(clippy::too_many_arguments)]
fn bridge_cross_z_gaps(
    observed: &[SurfaceCell],
    obs_cols: &ColumnGrid<(i32, u32)>,
    inferred: &mut Vec<(SurfaceCell, f32)>,
    columns: &ColumnGrid<i32>,
    metric_ctx: Option<(MetricOccupied<'_>, &[f32])>,
    config: SurfaceConfig,
    resolution: Option<f64>,
    max_step_cells: i32,
) {
    let eff_res = resolution
        .filter(|r| r.is_finite() && *r > 0.0)
        .or_else(|| metric_ctx.and_then(|(m, _)| (m.resolution > 0.0).then_some(f64::from(m.resolution))));
    let max_gap_cells = bridge_max_gap_cells(config, eff_res);
    if max_gap_cells <= 0 || observed.len() < 2 {
        return;
    }

    let per_hop = max_step_cells.clamp(1, 3);
    let max_rise_m_cells = eff_res.map_or(i32::MAX, |r| ((0.65 / r) + 1e-6).floor() as i32);
    let per_hop_m = metric_ctx.map_or(0.0, |(m, _)| {
        if m.step_limit_m > 0.0 {
            m.step_limit_m
        } else {
            per_hop as f32 * m.resolution
        }
    });

    let inf_cells: Vec<SurfaceCell> = inferred.iter().map(|&(c, _)| c).collect();
    let inf_cols = if inf_cells.is_empty() {
        ColumnGrid::Empty
    } else {
        ColumnGrid::from_sorted_indexed(&inf_cells)
    };
    let inf_slice = inferred.as_slice();

    let has_existing_near = |x: i32, y: i32, zk: i32, z_m: f32| -> bool {
        if let Some((_, obs_z)) = metric_ctx {
            any_surface_near(obs_cols, obs_z, x, y, z_m, 0.25)
                || any_z_near(&inf_cols, x, y, z_m, 0.15, |i| inf_slice[i].1)
        } else {
            obs_cols.get(x, y).is_some_and(|lvls| lvls.iter().any(|&(ez, _)| (ez - zk).abs() <= 1))
                || inf_cols.get(x, y).is_some_and(|lvls| lvls.iter().any(|&(ez, _)| ez == zk))
        }
    };
    let has_neighbor = |seed: SurfaceCell, seed_z: f32| -> bool {
        NEIGHBORS_8.iter().any(|&(dx, dy)| {
            let (nx, ny) = (seed.x + dx, seed.y + dy);
            if let Some((_, obs_z)) = metric_ctx {
                any_surface_near(obs_cols, obs_z, nx, ny, seed_z, per_hop_m + 1e-4)
                    || any_z_near(&inf_cols, nx, ny, seed_z, per_hop_m + 1e-4, |i| inf_slice[i].1)
            } else {
                [obs_cols, &inf_cols].into_iter().any(|src| {
                    src.get(nx, ny)
                        .is_some_and(|lvls| lvls.iter().any(|&(nz, _)| (nz - seed.z).abs() <= per_hop))
                })
            }
        })
    };

    let bridge_threads = if observed.len() >= 32_768 {
        crate::fast_grid::compute_workers_smt()
    } else {
        parallel_budget(observed.len())
    };
    let bridged: Vec<(SurfaceCell, f32)> =
        run_range_pool(observed.len(), bridge_threads, |start, end| {
            let mut local_bridged = Vec::new();
            let mut step_buf = Vec::with_capacity(max_gap_cells as usize);
            for idx in start..end {
                let a = observed[idx];
                let z1_m = metric_ctx.map_or(0.0, |(_, oz)| oz[idx]);
                let mut a_has_nb = None;
                for (dx, dy) in [(1, 0), (0, 1)] {
                    for gap in 1..=max_gap_cells {
                        let span = gap + 1;
                        let tx = a.x + dx * span;
                        let ty = a.y + dy * span;
                        let Some(targets) = obs_cols.get(tx, ty) else {
                            continue;
                        };
                        let max_dz_i = per_hop.saturating_mul(span).min(max_rise_m_cells);
                        let max_dz_m = metric_ctx.map_or(0.0, |(m, _)| {
                            let span_m = span as f32 * m.resolution;
                            (per_hop_m * span as f32)
                                .min(per_hop_m.max(span_m * 1.15))
                                .min(0.65)
                                + 1e-4
                        });
                        for &(z2, idx2) in targets {
                            let z2_m = metric_ctx.map_or(0.0, |(_, oz)| oz[idx2 as usize]);
                            if metric_ctx.is_some() {
                                let adz = (z2_m - z1_m).abs();
                                if adz < 0.01 || adz > max_dz_m {
                                    continue;
                                }
                            } else {
                                let dz = z2 - a.z;
                                if dz == 0 || dz.abs() > max_dz_i {
                                    continue;
                                }
                            }
                            let a_nb = *a_has_nb.get_or_insert_with(|| has_neighbor(a, z1_m));
                            if !a_nb && !has_neighbor(SurfaceCell::new(tx, ty, z2), z2_m) {
                                continue;
                            }
                            let base_z = a.z.min(z2);
                            let base_z_m = z1_m.min(z2_m);
                            step_buf.clear();
                            let mut prev_z = a.z;
                            let mut valid = true;
                            for k in 1..=gap {
                                let mx = a.x + dx * k;
                                let my = a.y + dy * k;
                                let (zk, z_k_m) = if let Some((m, _)) = metric_ctx {
                                    let zm = z1_m + (z2_m - z1_m) * (k as f32 / span as f32);
                                    ((zm / m.resolution - 0.5).floor() as i32, zm)
                                } else {
                                    let z = a.z + (((z2 - a.z) * k) as f32 / span as f32).round() as i32;
                                    if (z - prev_z).abs() > per_hop {
                                        valid = false;
                                        break;
                                    }
                                    (z, 0.0)
                                };
                                let cand = SurfaceCell::new(mx, my, zk);
                                let blocked = if let Some((m, obs_z)) = metric_ctx {
                                    has_existing_near(mx, my, zk, z_k_m)
                                        || !m.is_standable_at(mx, my, z_k_m)
                                        || has_trench_below_metric(
                                            mx, my, base_z_m, m, obs_cols, obs_z, false,
                                        )
                                } else {
                                    let has_trench_below = obs_cols.get(mx, my).is_some_and(|lvls| {
                                        lvls.iter().any(|&(ez, _)| {
                                            let drop = base_z - ez;
                                            drop >= 2 && drop <= config.clearance_cells
                                        })
                                    });
                                    has_existing_near(mx, my, zk, 0.0)
                                        || columns.contains_z(mx, my, zk)
                                        || has_trench_below
                                        || !is_standable(cand, columns, config.clearance_cells)
                                };
                                if blocked {
                                    valid = false;
                                    break;
                                }
                                step_buf.push((cand, z_k_m));
                                prev_z = zk;
                            }
                            if valid && (metric_ctx.is_some() || (z2 - prev_z).abs() <= per_hop) {
                                local_bridged.append(&mut step_buf);
                            }
                        }
                    }
                }
            }
            local_bridged
        });

    if !bridged.is_empty() {
        inferred.extend_from_slice(&bridged);
        if metric_ctx.is_some() {
            *inferred = dedup_inferred_metric(std::mem::take(inferred));
        } else {
            inferred.sort_unstable_by_key(|&(c, _)| c);
            inferred.dedup_by_key(|p| p.0);
        }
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
    let occ_any = |qx: i32, qy: i32, pred: &dyn Fn(usize) -> bool| {
        metric.grid.get(qx, qy).is_some_and(|m| m.iter().any(|&(_, i)| pred(i as usize)))
    };
    lvls.iter().any(|&(_, oidx)| {
        let oz = obs_z[oidx as usize];
        let drop = cand_z - oz;
        // Separate lower layer (>= 0.90 m below walked trajectory, matching TGS-Planner's
        // min_layer_separation) or a lower-story ceiling (>= 1.80 m empty room below `oz`)
        // is never a trench on this floor.
        let oz_is_ceiling = drop > 0.60
            && metric.grid.get(x, y).is_some_and(|col| {
                col.iter()
                    .filter_map(|&(_, i)| {
                        let top = metric.max_z[i as usize];
                        (top < oz - 0.15).then_some(top)
                    })
                    .reduce(f32::max)
                    .is_some_and(|below| oz - below >= 1.80)
            });
        if drop < 0.30 || (from_traj_prior && drop >= 0.90) || oz_is_ceiling {
            return false;
        }
        // Reject (0.60, 0.90) desks over ground outside trajectory prior, and
        // ground-backed [0.30, 0.60] curbs/retaining walls.
        if (drop > 0.60 && drop < 0.90 && !from_traj_prior)
            || (drop <= 0.60 && occ_any(x, y, &|i| metric.max_z[i] > oz - 0.60 && metric.min_z[i] < oz - 0.15))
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
        for dy in -r_scan..=r_scan {
            for dx in -r_scan..=r_scan {
                let (nx, ny) = (x + dx, y + dy);
                if drop >= 1.80
                    && occ_any(nx, ny, &|i| metric.max_z[i] >= oz + 1.80 && metric.max_z[i] <= cand_z - 0.30)
                {
                    ceil_hits += 1;
                    if ceil_hits >= 2 {
                        return false;
                    }
                }
                if (dx != 0 || dy != 0)
                    && any_surface_near(obs_cols, obs_z, nx, ny, cand_z, 0.25)
                    && occ_any(nx, ny, &|i| {
                        (metric.max_z[i] - oz).abs() <= 0.20 || (metric.floor_z[i] - oz).abs() <= 0.20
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
    approx_z: f32,
    layer_id: i32,
    phase: u8,
    passes: i32,
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    obs_z: &[f32],
) -> Option<(SurfaceCell, f32)> {
    let res = metric.resolution;
    let bin_w = metric_close_bin_width(res);
    // Any exact `cand_z` computed from bin `(layer_id, phase)` lies within `±0.5 * bin_w`
    // of `approx_z`. Fast-reject candidates guaranteed to collide with an existing same-column
    // observed floor or solid wall BEFORE running the 1..=6 neighbor ring scan.
    let half_bin = 0.5 * bin_w + 1e-4;
    let obs_margin = 0.30 - half_bin;
    if obs_margin > 0.0
        && obs_cols.any_entry(x, y, |_, idx| (approx_z - obs_z[idx as usize]).abs() < obs_margin)
    {
        return None;
    }
    let lo_sure = approx_z + half_bin - 0.05;
    let hi_sure = approx_z - half_bin + metric.clearance_m - 1e-4;
    if hi_sure > lo_sure
        && metric.grid.any_entry(x, y, |_, idx| {
            let i = idx as usize;
            metric.max_z[i] > lo_sure && metric.min_z[i] < hi_sure
        })
    {
        return None;
    }

    let max_r = passes.clamp(1, 6);
    let offset = (phase as f32) * (bin_w * 0.25);
    let bin_z_lo = offset + (layer_id as f32) * bin_w;
    let bin_z_hi = offset + ((layer_id + 1) as f32) * bin_w;
    let fast_lo = bin_z_lo - 1e-4;
    let fast_hi = bin_z_hi + 1e-4;
    let safe_lo = bin_z_lo + 1e-4;
    let safe_hi = bin_z_hi - 1e-4;
    let mut sum = 0.0_f32;
    let mut cnt = 0u32;

    let match_idx = |idx: u32| -> Option<f32> {
        let zm = obs_z[idx as usize];
        if zm < fast_lo || zm > fast_hi {
            return None;
        }
        ((zm >= safe_lo && zm <= safe_hi) || metric_close_bin(zm, bin_w, phase) == layer_id)
            .then_some(zm)
    };

    if let Some((min_x, min_y, width, height, slots, values)) = obs_cols.dense_parts() {
        let lx = x - min_x;
        let ly = y - min_y;
        let w_i = width as i32;
        let h_i = height as i32;
        let visit_slot = |slot_idx: usize, sum: &mut f32, cnt: &mut u32| {
            let s = slots[slot_idx];
            if s.len == 0 {
                return;
            }
            if s.inline_z != i16::MIN {
                if let Some(zm) = match_idx(s.start) {
                    *sum += zm;
                    *cnt += 1;
                }
            } else {
                let st = s.start as usize;
                for &(_, idx) in &values[st..st + s.len as usize] {
                    if let Some(zm) = match_idx(idx) {
                        *sum += zm;
                        *cnt += 1;
                    }
                }
            }
        };
        for r in 1..=max_r {
            if lx >= r && lx + r < w_i && ly >= r && ly + r < h_i {
                let base = (ly as usize) * width + (lx as usize);
                let ru = r as usize;
                let top_row = base - ru * width;
                let bot_row = base + ru * width;
                for dx in (top_row - ru)..=(top_row + ru) {
                    visit_slot(dx, &mut sum, &mut cnt);
                }
                for dx in (bot_row - ru)..=(bot_row + ru) {
                    visit_slot(dx, &mut sum, &mut cnt);
                }
                let mut row_ptr = top_row + width;
                while row_ptr < bot_row {
                    visit_slot(row_ptr - ru, &mut sum, &mut cnt);
                    visit_slot(row_ptr + ru, &mut sum, &mut cnt);
                    row_ptr += width;
                }
            } else {
                for dx in -r..=r {
                    for &dy in &[-r, r] {
                        let qx = lx + dx;
                        let qy = ly + dy;
                        if qx >= 0 && qx < w_i && qy >= 0 && qy < h_i {
                            visit_slot((qy as usize) * width + (qx as usize), &mut sum, &mut cnt);
                        }
                    }
                }
                for dy in (-r + 1)..=(r - 1) {
                    let qy = ly + dy;
                    if qy < 0 || qy >= h_i {
                        continue;
                    }
                    let row = (qy as usize) * width;
                    for &dx in &[-r, r] {
                        let qx = lx + dx;
                        if qx >= 0 && qx < w_i {
                            visit_slot(row + (qx as usize), &mut sum, &mut cnt);
                        }
                    }
                }
            }
            if cnt > 0 {
                break;
            }
        }
    } else {
        for r in 1..=max_r {
            for dx in -r..=r {
                for &dy in &[-r, r] {
                    obs_cols.any_entry(x + dx, y + dy, |_, idx| {
                        if let Some(zm) = match_idx(idx) {
                            sum += zm;
                            cnt += 1;
                        }
                        false
                    });
                }
            }
            for dy in (-r + 1)..=(r - 1) {
                for &dx in &[-r, r] {
                    obs_cols.any_entry(x + dx, y + dy, |_, idx| {
                        if let Some(zm) = match_idx(idx) {
                            sum += zm;
                            cnt += 1;
                        }
                        false
                    });
                }
            }
            if cnt > 0 {
                break;
            }
        }
    }
    let cand_z = if cnt > 0 {
        sum / cnt as f32
    } else {
        approx_z
    };
    let cz = (cand_z / res - 0.5).floor() as i32;
    let cell = SurfaceCell::new(x, y, cz);
    // Reject stacking near an existing observed floor in the same column before checking
    // standability and the bounded trench neighborhood scan.
    let has_nearby_obs = obs_cols.any_entry(x, y, |oz_cell, idx| {
        oz_cell == cz || (cand_z - obs_z[idx as usize]).abs() < 0.30
    });
    if has_nearby_obs
        || !metric.is_standable_at(x, y, cand_z)
        || has_trench_below_metric(x, y, cand_z, metric, obs_cols, obs_z, false)
    {
        return None;
    }
    Some((cell, cand_z))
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
fn close_holes_metric_from_obs(
    metric: MetricOccupied<'_>,
    obs_cols: &ColumnGrid<(i32, u32)>,
    observed: &[SurfaceCell],
    obs_z: &[f32],
    z_min: f32,
    z_max: f32,
    config: SurfaceConfig,
) -> Vec<(SurfaceCell, f32)> {
    let passes = config.effective_closing_passes();
    if passes == 0 || observed.len() < 2 || !z_min.is_finite() || !z_max.is_finite() {
        return Vec::new();
    }
    let bin_w = metric_close_bin_width(metric.resolution);
    let min_bin = metric_close_bin(z_min, bin_w, (METRIC_CLOSE_PHASES - 1) as u8);
    let max_bin = metric_close_bin(z_max, bin_w, 0);
    let span = i64::from(max_bin) - i64::from(min_bin) + 1;

    let mut owned_layers: Vec<(i32, u8, Vec<(i32, i32)>)> = Vec::new();
    if span > 0 && span <= 4096 {
        let span_u = span as usize;
        // Flat L1-hot bucket arrays eliminate 4x BTreeMap lookups per observed surface cell.
        let mut buckets: [Vec<Vec<(i32, i32)>>; METRIC_CLOSE_PHASES] =
            std::array::from_fn(|_| vec![Vec::new(); span_u]);
        for (c, &zm) in observed.iter().zip(obs_z) {
            let xy = (c.x, c.y);
            for (p, phase_bins) in buckets.iter_mut().enumerate() {
                let b = metric_close_bin(zm, bin_w, p as u8);
                let idx = (b - min_bin) as usize;
                phase_bins[idx].push(xy);
            }
        }
        for (p, phase_bins) in buckets.into_iter().enumerate() {
            for (off, layer) in phase_bins.into_iter().enumerate() {
                if layer.len() >= 2 {
                    owned_layers.push((min_bin + off as i32, p as u8, layer));
                }
            }
        }
    } else {
        let mut by_phase: [crate::fast_grid::FastHashMap<i32, Vec<(i32, i32)>>; METRIC_CLOSE_PHASES] =
            std::array::from_fn(|_| crate::fast_grid::FastHashMap::default());
        for (c, &zm) in observed.iter().zip(obs_z) {
            let xy = (c.x, c.y);
            for (p, map) in by_phase.iter_mut().enumerate() {
                map.entry(metric_close_bin(zm, bin_w, p as u8))
                    .or_default()
                    .push(xy);
            }
        }
        for (p, map) in by_phase.into_iter().enumerate() {
            for (bin, layer) in map {
                if layer.len() >= 2 {
                    owned_layers.push((bin, p as u8, layer));
                }
            }
        }
    }
    if owned_layers.is_empty() {
        return Vec::new();
    }
    let budget = parallel_budget(owned_layers.iter().map(|(_, _, l)| l.len()).sum());
    owned_layers.sort_unstable_by(|a, b| b.2.len().cmp(&a.2.len()));

    // Stage 1 + Stage 2: collect 2D closing candidates in L1 row-major order and deduplicate
    // across the 4 overlapping phases BEFORE running ring lookup, standability, and trench checks.
    // When coordinate & phase-bin spans fit in 21+21+22 bits (always true for maps < 200 km),
    // pack `(x, y, q = layer_id * 4 + phase)` into a single 8-byte `u64` sorted directly per
    // disjoint X-bin across workers (zero single-threaded scatter pass, pure integer sort).
    let (mut obs_min_x, mut obs_max_x, mut obs_min_y, mut obs_max_y) =
        (i32::MAX, i32::MIN, i32::MAX, i32::MIN);
    for c in observed {
        obs_min_x = obs_min_x.min(c.x);
        obs_max_x = obs_max_x.max(c.x);
        obs_min_y = obs_min_y.min(c.y);
        obs_max_y = obs_max_y.max(c.y);
    }
    let pad = passes as i32;
    let bx0 = i64::from(obs_min_x) - i64::from(pad);
    let bx1 = i64::from(obs_max_x) + i64::from(pad);
    let by0 = i64::from(obs_min_y) - i64::from(pad);
    let by1 = i64::from(obs_max_y) + i64::from(pad);
    let min_q = i64::from(min_bin) * 4;
    let max_q = i64::from(max_bin) * 4 + (METRIC_CLOSE_PHASES as i64 - 1);
    let span_x_i = (bx1 - bx0 + 1).max(1);
    let span_y_i = (by1 - by0 + 1).max(1);
    let span_q_i = (max_q - min_q + 1).max(1);
    let can_pack_u64 =
        span_x_i <= (1 << 21) && span_y_i <= (1 << 21) && span_q_i <= (1 << 22);

    if can_pack_u64 {
        // Fuse Stage 2 (u64 sort + phase dedup) + Stage 3 (ring/trench verify + per-bin final dedup)
        // per disjoint X-bin across SMT workers: zero intermediate merge copy and zero global final sort.
        let verify_workers = if observed.len() >= 32_768 {
            crate::fast_grid::compute_workers_smt()
        } else {
            budget
        };
        let n_bins = if verify_workers <= 1 {
            1
        } else {
            (verify_workers * 2).clamp(8, 32)
        };
        let bin_width_x = ((span_x_i as usize).div_ceil(n_bins)).max(1);
        let layers_ref = owned_layers.as_slice();
        let next_layer = std::sync::atomic::AtomicUsize::new(0);
        let next_l_ref = &next_layer;
        let stage1_workers = budget.min(owned_layers.len()).max(1);
        let worker_bins: Vec<Vec<Vec<u64>>> = parallel_map_workers(stage1_workers, |_, _| {
            let mut buffers = BitBuffers::new();
            let mut local_bins: Vec<Vec<u64>> = (0..n_bins).map(|_| Vec::new()).collect();
            loop {
                let i = next_l_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if i >= layers_ref.len() {
                    break;
                }
                let (layer_id, phase, ref layer) = layers_ref[i];
                let q_off = (i64::from(layer_id) * 4 + i64::from(phase) - min_q) as u64;
                close_2d_layer_row_major(layer, passes, &mut buffers, |x, y| {
                    let dx = (i64::from(x) - bx0) as u64;
                    let dy = (i64::from(y) - by0) as u64;
                    let key = (dx << 43) | (dy << 22) | q_off;
                    let b = ((dx as usize) / bin_width_x).min(n_bins - 1);
                    local_bins[b].push(key);
                });
            }
            local_bins
        });
        let step_q = bin_w * 0.25;
        let wb_ref = worker_bins.as_slice();
        let next_bin = std::sync::atomic::AtomicUsize::new(0);
        let next_b_ref = &next_bin;
        let mut bin_parts: Vec<(usize, Vec<(SurfaceCell, f32)>)> =
            parallel_map_workers(verify_workers.min(n_bins).max(1), |_, _| {
                let mut out = Vec::new();
                loop {
                    let b = next_b_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if b >= n_bins {
                        break;
                    }
                    let total_b: usize = wb_ref.iter().map(|wb| wb[b].len()).sum();
                    if total_b == 0 {
                        continue;
                    }
                    let mut keys = Vec::with_capacity(total_b);
                    for wb in wb_ref {
                        keys.extend_from_slice(&wb[b]);
                    }
                    keys.sort_unstable();
                    let mut verified_b: Vec<(SurfaceCell, f32)> = Vec::new();
                    let mut last_xy = u64::MAX;
                    let mut last_z = f32::NEG_INFINITY;
                    for key in keys {
                        let xy = key >> 22;
                        let q = min_q + (key & ((1u64 << 22) - 1)) as i64;
                        let layer_id = q.div_euclid(4) as i32;
                        let phase = q.rem_euclid(4) as u8;
                        let approx_z = (layer_id as f32 + 0.5) * bin_w + (phase as f32) * step_q;
                        if xy == last_xy && (approx_z - last_z).abs() <= 0.12 {
                            continue;
                        }
                        last_xy = xy;
                        last_z = approx_z;
                        let x = (bx0 + ((key >> 43) as i64)) as i32;
                        let y = (by0 + (((key >> 22) & ((1u64 << 21) - 1)) as i64)) as i32;
                        if let Some(pair) = close_layer_metric_candidate(
                            x, y, approx_z, layer_id, phase, pad, metric, obs_cols, obs_z,
                        ) {
                            verified_b.push(pair);
                        }
                    }
                    let deduped_b = dedup_inferred_metric(verified_b);
                    out.push((b, deduped_b));
                }
                out
            })
            .into_iter()
            .flatten()
            .collect();
        bin_parts.sort_unstable_by_key(|p| p.0);
        let total: usize = bin_parts.iter().map(|p| p.1.len()).sum();
        let mut merged = Vec::with_capacity(total);
        for (_, part) in bin_parts {
            merged.extend_from_slice(&part);
        }
        return merged;
    }

    let mut raw_cands: Vec<RawMetricCandidate> =
        run_layer_pool(&owned_layers, budget, |&(layer_id, phase, ref layer), buffers, out| {
            let approx_z = (layer_id as f32 + 0.5) * bin_w + (phase as f32) * (bin_w * 0.25);
            close_2d_layer_row_major(layer, passes, buffers, |x, y| {
                out.push(RawMetricCandidate { x, y, approx_z, layer_id, phase });
            });
        });
    if raw_cands.is_empty() {
        return Vec::new();
    }
    raw_cands.sort_unstable_by(|a, b| {
        (a.x, a.y)
            .cmp(&(b.x, b.y))
            .then_with(|| a.approx_z.total_cmp(&b.approx_z))
            .then_with(|| a.phase.cmp(&b.phase))
    });
    let mut unique_cands = Vec::with_capacity(raw_cands.len() / 2 + 1);
    for c in raw_cands {
        if unique_cands.last().is_some_and(|p: &RawMetricCandidate| {
            p.x == c.x && p.y == c.y && (c.approx_z - p.approx_z).abs() <= 0.12
        }) {
            continue;
        }
        unique_cands.push(c);
    }
    let verify_threads = if budget <= 1 || unique_cands.len() < 1_024 {
        1
    } else {
        budget.min(unique_cands.len() / 512).max(1)
    };
    let unique_ref = unique_cands.as_slice();
    let verified = run_range_pool(unique_ref.len(), verify_threads, |start, end| {
        unique_ref[start..end]
            .iter()
            .filter_map(|c| {
                close_layer_metric_candidate(
                    c.x, c.y, c.approx_z, c.layer_id, c.phase, pad, metric, obs_cols, obs_z,
                )
            })
            .collect()
    });
    dedup_inferred_metric(verified)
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
    let col_of = |x: f64, y: f64| ((x / res).floor() as i32, (y / res).floor() as i32);
    let r_probe = ((0.25 / res).round() as i32).clamp(1, 3);
    let r_witness = ((0.80 / res).round() as i32).clamp(2, 8);

    // 1. Auto-estimate sensor height above ground from measured hits under the trajectory.
    let Some(sensor_h) = crate::pcd::estimate_trajectory_sensor_height(
        trajectory,
        res,
        support_height_hint_m,
        |cx, cy, visit| {
            for &(_, oidx) in obs_cols.get(cx, cy).unwrap_or(&[]) {
                visit(observed_z[oidx as usize]);
            }
        },
    ) else {
        return;
    };

    // Detect continuous sloped stair segments along the walked trajectory so stacked
    // multi-level flights keep strict vertical sheet separation and are never mis-flagged
    // as underground craters by higher treads ahead in the 0.30..0.70 m ring.
    let on_stair_seg: Vec<bool> = (0..trajectory.len())
        .map(|k| {
            let (lo, hi) = (k.saturating_sub(2), (k + 2).min(trajectory.len() - 1));
            if hi <= lo {
                return false;
            }
            let (a, b) = (trajectory[lo], trajectory[hi]);
            let (dxy, dz) = ((b[0] - a[0]).hypot(b[1] - a[1]), (b[2] - a[2]).abs());
            dxy <= 2.40 && dz >= 0.12 && (dz / dxy.max(0.20)) >= 0.18
        })
        .collect();

    // 2. Anchor each pose's ground Z to nearby measured support when present.
    let r_ring_hi = (0.70 / res).ceil().clamp(2.0, 14.0) as i32;
    let (r_ring_lo_sq, r_ring_hi_sq) = ((0.30 / res).powi(2), (0.70 / res).powi(2));
    // True when `(cx, cy, gz)` sits > 0.15 m below an observed floor surrounding it in
    // >= 3 of 4 XY quadrants (0.30..0.70 m ring) with zero observed floor near/below `gz`.
    let is_under_ring_floor = |cx: i32, cy: i32, gz: f32| -> bool {
        let mut quad_mask = 0u8;
        for dx in -r_ring_hi..=r_ring_hi {
            for dy in -r_ring_hi..=r_ring_hi {
                let d2 = f64::from(dx * dx + dy * dy);
                if d2 < r_ring_lo_sq - 1e-6 || d2 > r_ring_hi_sq + 1e-6 {
                    continue;
                }
                for &(_, oidx) in obs_cols.get(cx + dx, cy + dy).unwrap_or(&[]) {
                    let oz = observed_z[oidx as usize];
                    if oz >= gz - 0.45 && oz <= gz + 0.15 {
                        return false;
                    }
                    if oz > gz + 0.15 && oz <= gz + 0.70 {
                        quad_mask |= 1u8 << (u8::from(dx >= 0) | (u8::from(dy >= 0) << 1));
                    }
                }
            }
        }
        quad_mask.count_ones() >= 3
    };

    let (mut pose_gz, mut pose_witness) =
        (Vec::with_capacity(trajectory.len()), Vec::with_capacity(trajectory.len()));
    for (k, &[px, py, pz]) in trajectory.iter().enumerate() {
        let (cx0, cy0) = col_of(px, py);
        let est_gz = pz as f32 - sensor_h;
        let stair = on_stair_seg[k];
        // On sloped stairs, only snap to observed ground in the pose's own column so a
        // blind tread keeps its continuous `pz - sensor_h` elevation.
        let (r_snap, max_probe, max_wit) = if stair { (0, 0.18, 0.28) } else { (r_probe, 0.25, 0.50) };
        let (snapped, has_witness) =
            if let Some(gz) = nearest_obs_z(obs_cols, observed_z, cx0, cy0, r_snap, est_gz, max_probe, false) {
                (gz, true)
            } else if let Some(wz) = nearest_obs_z(obs_cols, observed_z, cx0, cy0, r_witness, est_gz, max_wit, true) {
                let gz = if !stair && wz > est_gz + 0.15 && is_under_ring_floor(cx0, cy0, est_gz) {
                    wz
                } else {
                    est_gz
                };
                (gz, true)
            } else {
                (est_gz, false)
            };
        pose_gz.push(snapped);
        pose_witness.push(has_witness);
    }

    // Bridge bounded blind spans strictly anchored on both ends by real observed support.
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
            let continuous = ((run_start - 1)..=run_end).all(|k| {
                let (a, b) = (trajectory[k], trajectory[k + 1]);
                let step = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
                span_3d += step;
                step <= 1.5
            });
            if continuous && span_3d <= 4.5 {
                pose_witness[run_start..=run_end].fill(true);
            }
        }
        run_start = run_end + 1;
    }

    let has_obs_near = |cx: i32, cy: i32, gz: f32| any_surface_near(obs_cols, observed_z, cx, cy, gz, 0.16);
    let has_trench_below = |cx: i32, cy: i32, gz: f32| {
        has_trench_below_metric(cx, cy, gz, metric, obs_cols, observed_z, true)
    };

    // Blind centerline stays within `<= 0.20 m`; wider lateral cells (`0.20..0.45 m`)
    // require outward observed floor (`<= 1.40 m`) or an enclosing wall (`<= 0.60 m`).
    const BLIND_CENTER_HW: f64 = 0.20;
    const MAX_LATERAL_HW: f64 = 0.45;
    const OUTWARD_WITNESS_MAX: f64 = 1.40;
    const ENCLOSING_WALL_MAX: f64 = 0.60;
    const POSE_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0),
        (0.7071, 0.7071), (0.7071, -0.7071), (-0.7071, 0.7071), (-0.7071, -0.7071),
    ];
    let lat_steps = (MAX_LATERAL_HW / (0.5 * res)).ceil() as i32;
    let witness_steps = (OUTWARD_WITNESS_MAX / (0.5 * res)).ceil() as i32;
    let has_outward_floor = |x: f64, y: f64, dir_x: f64, dir_y: f64, gz: f32| -> bool {
        for s in 1..=witness_steps {
            let d = f64::from(s) * 0.5 * res;
            if d > OUTWARD_WITNESS_MAX + 1e-6 {
                break;
            }
            let (cx, cy) = col_of(x + dir_x * d, y + dir_y * d);
            if has_trench_below(cx, cy, gz) {
                return false;
            }
            if any_surface_near(obs_cols, observed_z, cx, cy, gz, 0.30) {
                return true;
            }
            if !metric.is_standable_at(cx, cy, gz) {
                return d <= ENCLOSING_WALL_MAX + 1e-6
                    && metric.grid.get(cx, cy).is_some_and(|m| {
                        m.iter().any(|&(_, midx)| metric.max_z[midx as usize] >= gz + 0.50)
                    });
            }
        }
        false
    };

    let stair_center_clearance = (metric.clearance_m - 0.10).max(0.45);
    let mut added: Vec<(SurfaceCell, f32)> = Vec::new();
    let mut try_emit = |x: f64, y: f64, gz: f32, stair_center: bool| -> bool {
        let (cx, cy) = col_of(x, y);
        if has_obs_near(cx, cy, gz) {
            return true;
        }
        let clr = if stair_center { stair_center_clearance } else { metric.clearance_m };
        if has_trench_below(cx, cy, gz) || !metric.is_standable_with_clearance(cx, cy, gz, clr) {
            return false;
        }
        added.push((SurfaceCell::new(cx, cy, (f64::from(gz) / res - 0.5).floor() as i32), gz));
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
                let (wx, wy) = (x + dir_x * dist, y + dir_y * dist);
                if (dist > BLIND_CENTER_HW + 1e-6 && !has_outward_floor(wx, wy, dir_x, dir_y, gz))
                    || !try_emit(wx, wy, gz, stair && dist <= BLIND_CENTER_HW + 1e-6)
                {
                    break;
                }
            }
        }
    };

    // Drop un-snapped crouched/underground poses on flat ground before emitting segments.
    for k in 0..trajectory.len() {
        if pose_witness[k] && !on_stair_seg[k] {
            let (cx, cy) = col_of(trajectory[k][0], trajectory[k][1]);
            if !has_obs_near(cx, cy, pose_gz[k]) && is_under_ring_floor(cx, cy, pose_gz[k]) {
                pose_witness[k] = false;
            }
        }
    }

    // 3. Emit safety-checked walked-corridor cells along consecutive trajectory segments.
    for k in 0..trajectory.len() {
        if pose_witness[k] {
            emit_with_rays(trajectory[k][0], trajectory[k][1], pose_gz[k], &POSE_DIRS, on_stair_seg[k]);
        }
        if k + 1 >= trajectory.len() || !(pose_witness[k] && pose_witness[k + 1]) {
            continue;
        }
        let (a, b) = (trajectory[k], trajectory[k + 1]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let (dxy, dz) = (dx.hypot(dy), f64::from(pose_gz[k + 1] - pose_gz[k]));
        if dxy > 1.80 || dz.abs() > 1.25 || dz.abs() / dxy.max(0.20) > 0.85 {
            continue;
        }
        let seg_stair = on_stair_seg[k] || on_stair_seg[k + 1] || dz.abs() >= 0.08;
        let n_steps = ((dxy / (0.5 * res)).ceil() as usize).max(1);
        let (nx, ny) = if dxy > 1e-4 { (-dy / dxy, dx / dxy) } else { (1.0, 0.0) };
        let seg_dirs = [(-nx, -ny), (nx, ny)];
        for s in 0..=n_steps {
            let t = s as f64 / n_steps as f64;
            let gz = pose_gz[k] + (pose_gz[k + 1] - pose_gz[k]) * (t as f32);
            emit_with_rays(a[0] + dx * t, a[1] + dy * t, gz, &seg_dirs, seg_stair);
        }
    }

    if !added.is_empty() {
        inferred.extend_from_slice(&added);
        *inferred = dedup_inferred_metric(std::mem::take(inferred));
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

#[cfg(test)]
mod tests {
    use super::*;

    fn reference_close_holes(
        columns: &ColumnGrid<i32>,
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
                    if !is_standable(candidate, columns, config.clearance_cells) {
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
            for passes in [1u32, 2, 3] {
                let cfg = SurfaceConfig {
                    clearance_cells: 3,
                    closing_passes: passes,
                    closing_radius_cells: 0.0,
                };
                let got: Vec<SurfaceCell> = close_holes(&columns, &by_z, cfg)
                    .into_iter()
                    .map(|(c, _)| c)
                    .collect();
                let expected = reference_close_holes(&columns, &by_z, cfg);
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

    // Walked 2F blind landing 0.97 m above an observed 1F ceiling (drop >= 0.90 m) must
    // still heal along the trajectory and up to enclosing stairwell walls, matching TGS-Planner.
    #[test]
    fn traj_landing_heals_over_lower_ceiling() {
        let res = 0.10_f64;
        let z_2f = 3.85_f32;
        let z_1f_ceil = 2.88_f32; // drop = 0.97 m >= 0.90 m layer separation
        let cz_2f = (f64::from(z_2f) / res - 0.5).floor() as i32;
        let cz_ceil = (f64::from(z_1f_ceil) / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=30 {
            for cy in 0..=12 {
                // Enclosing stairwell sidewalls at cy == 0 and cy == 12 rising above 2F.
                if cy == 0 || cy == 12 {
                    for k in 0..=12 {
                        let wz = z_2f + k as f32 * 0.10;
                        let cz = (f64::from(wz) / res - 0.5).floor() as i32;
                        raw.push((SurfaceCell::new(cx, cy, cz), wz));
                    }
                    continue;
                }
                // Observed 1F ceiling spans the blind 2F landing region cx in 10..=20.
                if (10..=20).contains(&cx) {
                    raw.push((SurfaceCell::new(cx, cy, cz_ceil), z_1f_ceil));
                } else {
                    raw.push((SurfaceCell::new(cx, cy, cz_2f), z_2f));
                }
            }
        }
        raw.sort_unstable_by_key(|&(c, _)| c);
        raw.dedup_by_key(|p| p.0);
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
        let traj: Vec<[f64; 3]> = (3..=27)
            .step_by(3)
            .map(|cx| [cx as f64 * res + 0.05, 0.65, f64::from(z_2f) + 0.40])
            .collect();
        let (sm, _, inf_z) = extract_surfaces_from_sorted_metric_with_traj(
            &occ,
            cfg,
            Some(res),
            3,
            Some(metric),
            &traj,
            0.40,
        );
        let inf_z = inf_z.expect("metric mode returns inferred elevations");
        let idx = sm
            .inferred
            .iter()
            .position(|c| c.x == 15 && c.y == 6 && (c.z - cz_2f).abs() <= 1)
            .expect("walked 2F blind landing over 1F ceiling (drop=0.97 m) must heal");
        assert!((inf_z[idx] - z_2f).abs() < 0.10);
    }

    // Pure-PCD close_holes closes a 2F slab pinhole 0.84 m above a 1F ceiling that spans an
    // empty >= 1.80 m room below, while desks over a ground floor stay rejected.
    #[test]
    fn close_holes_heals_2f_over_1f_ceiling() {
        let res = 0.10_f64;
        let (z_1f, z_ceil, z_2f) = (-0.30_f32, 2.92_f32, 3.76_f32);
        let cz_1f = (f64::from(z_1f) / res - 0.5).floor() as i32;
        let cz_ceil = (f64::from(z_ceil) / res - 0.5).floor() as i32;
        let cz_2f = (f64::from(z_2f) / res - 0.5).floor() as i32;
        let mut raw: Vec<(SurfaceCell, f32)> = Vec::new();
        for cx in 0..=24 {
            for cy in 0..=24 {
                raw.push((SurfaceCell::new(cx, cy, cz_1f), z_1f));
                raw.push((SurfaceCell::new(cx, cy, cz_ceil), z_ceil));
                if !(cx == 12 && cy == 12) {
                    raw.push((SurfaceCell::new(cx, cy, cz_2f), z_2f));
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
            &occ, cfg, Some(res), 3, Some(metric), &[], 0.0,
        );
        assert!(
            sm.inferred.iter().any(|c| c.x == 12 && c.y == 12 && (c.z - cz_2f).abs() <= 1),
            "2F pinhole over 1F ceiling (with 3.22 m room below) must close in pure-PCD mode"
        );
    }
}
