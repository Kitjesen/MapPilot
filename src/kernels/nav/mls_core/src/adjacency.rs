use crate::fast_grid::{fast_map_with_capacity, ColumnGrid};
use crate::{GraphConfig, SurfaceCell};

const PARALLEL_THRESHOLD_CELLS: usize = 131_072;
const MAX_THREADS: usize = 4;

#[derive(Clone, Copy)]
pub(crate) struct MetricStep<'a> {
    pub(crate) surface_z: &'a [f32],
    pub(crate) limit: f32,
    pub(crate) check_flat: bool,
    pub(crate) resolution: f32,
}

impl<'a> MetricStep<'a> {
    #[inline]
    pub(crate) fn new(surface_z: &'a [f32], limit: f32, resolution: f64) -> Option<Self> {
        if limit <= 0.0 || surface_z.is_empty() {
            return None;
        }
        let check_flat = resolution.is_finite() && resolution > f64::from(limit) - 1e-6;
        let res = if resolution.is_finite() && resolution > 1e-4 {
            resolution as f32
        } else {
            0.20
        };
        Some(Self {
            surface_z,
            limit,
            check_flat,
            resolution: res,
        })
    }

    #[inline(always)]
    pub(crate) fn from_flag(
        surface_z: &'a [f32],
        limit: f32,
        check_flat: bool,
        resolution: f64,
    ) -> Option<Self> {
        if limit <= 0.0 || surface_z.is_empty() {
            return None;
        }
        let res = if resolution.is_finite() && resolution > 1e-4 {
            resolution as f32
        } else {
            0.20
        };
        Some(Self {
            surface_z,
            limit,
            check_flat,
            resolution: res,
        })
    }

    #[inline(always)]
    fn ok(self, src_idx: usize, dst_idx: u32) -> bool {
        (self.surface_z[dst_idx as usize] - self.surface_z[src_idx]).abs() <= self.limit + 1e-4
    }
}

#[inline(always)]
fn metric_step_ok(src_idx: usize, dst_idx: u32, metric: Option<MetricStep<'_>>) -> bool {
    metric.is_none_or(|m| m.ok(src_idx, dst_idx))
}

#[inline(always)]
fn diag_flat_ok(
    cell_idx: usize,
    diag_idx: u32,
    c1: u32,
    c2: u32,
    flat: Option<MetricStep<'_>>,
) -> bool {
    let Some(m) = flat else {
        return true;
    };
    m.ok(cell_idx, diag_idx) && m.ok(diag_idx as usize, c1) && m.ok(diag_idx as usize, c2)
}

/// Compact CSR adjacency storing `(neighbor_cell_idx, base_cost)` per surface cell.
#[derive(Clone, Debug, Default)]
pub(crate) struct CsrAdjacency {
    offsets: Vec<u32>,
    edges: Vec<(u32, f32)>,
}

impl CsrAdjacency {
    pub(crate) fn from_parts(offsets: Vec<u32>, edges: Vec<(u32, f32)>) -> Self {
        Self { offsets, edges }
    }

    pub(crate) fn empty(num_cells: usize) -> Self {
        Self {
            offsets: vec![0; num_cells + 1],
            edges: Vec::new(),
        }
    }

    #[inline]
    pub(crate) fn edge_count(&self) -> usize {
        self.edges.len()
    }

    #[inline]
    pub(crate) fn neighbors(&self, index: usize) -> &[(u32, f32)] {
        let start = self.offsets[index] as usize;
        let end = self.offsets[index + 1] as usize;
        &self.edges[start..end]
    }
}

/// Precompiled integer check step for `line_continuous(x, y, z, dx, dy, dz)`.
#[derive(Clone, Copy, Debug)]
struct StencilStep {
    /// Primary column offset `(ox, oy)` relative to source; `ox == i32::MIN` skips primary.
    ox: i32,
    oy: i32,
    /// Relative acceptable z band `[z + dlo, z + dhi]`.
    dlo: i32,
    dhi: i32,
    /// 0 = no corner check, 1 = OR (steps > 1 diagonal step), 2 = AND (steps == 1 diagonal).
    diag_mode: u8,
    diag_ax: i32,
    diag_ay: i32,
    diag_bx: i32,
    diag_by: i32,
}

#[derive(Clone, Copy, Debug)]
struct RiseEntry {
    rise: i32,
    cost: f32,
    run: f32,
    /// Nonzero only for 1-cell hops exceeding integer `rise / run > max_slope`, requiring
    /// metric `surface_z` slope verification (`0.0` = integer-approved for all modes).
    metric_max_slope: f32,
    pos_start: u32,
    pos_len: u16,
    neg_start: u32,
    neg_len: u16,
}

impl RiseEntry {
    #[inline(always)]
    fn allows_metric_slope(self, cell_idx: usize, other: u32, metric: Option<MetricStep<'_>>) -> bool {
        if self.metric_max_slope <= 0.0 {
            return true;
        }
        let Some(m) = metric else {
            return false;
        };
        let dz_m = (m.surface_z[other as usize] - m.surface_z[cell_idx]).abs();
        let eff_run_m = (self.run * m.resolution).max(0.28);
        dz_m <= self.metric_max_slope * eff_run_m + 0.02
    }
}

#[derive(Clone, Copy, Debug)]
struct RiseColumn {
    dx: i32,
    dy: i32,
    entry_start: u32,
    entry_len: u16,
}

/// Precompiled offsets and integer continuity stencils shared by eager CSR build
/// and on-the-fly local neighborhood / edge verification queries.
#[derive(Clone, Debug)]
pub(crate) struct AdjacencySpec {
    max_rise: i32,
    diag_cost: f32,
    rise_columns: Vec<RiseColumn>,
    rise_entries: Vec<RiseEntry>,
    stencils: Vec<StencilStep>,
}

fn compile_stencil(
    dx: i32,
    dy: i32,
    dz: i32,
    max_slope: f32,
    pool: &mut Vec<StencilStep>,
) -> (u32, u16) {
    let start = pool.len() as u32;
    let z_lo_rel = 0.min(dz);
    let z_hi_rel = 0.max(dz);
    let steps = dx.abs().max(dy.abs());
    if steps <= 1 {
        if dx != 0 && dy != 0 {
            pool.push(StencilStep {
                ox: i32::MIN,
                oy: 0,
                dlo: z_lo_rel,
                dhi: z_hi_rel,
                diag_mode: 2,
                diag_ax: dx,
                diag_ay: 0,
                diag_bx: 0,
                diag_by: dy,
            });
        }
        return (start, (pool.len() as u32 - start) as u16);
    }

    let samples = steps * 2;
    let mut prev_ox = 0;
    let mut prev_oy = 0;
    let mut seen_primary: Vec<(i32, i32, i32, i32)> = Vec::new();
    for k in 1..samples {
        let t = k as f32 / samples as f32;
        let ox = (dx as f32 * t).round() as i32;
        let oy = (dy as f32 * t).round() as i32;
        let z_mid_rel = (dz as f32 * t).round() as i32;
        let mut dlo = z_lo_rel.max(z_mid_rel - 1);
        let mut dhi = z_hi_rel.min(z_mid_rel + 1);
        if max_slope > 0.0 && (ox != 0 || oy != 0) && (ox != dx || oy != dy) {
            // Bound intermediate height from both endpoints (allowing 0.5-cell Z quantization)
            // so multi-cell steps cannot bridge a vertical cliff.
            let r_src = (ox as f32).hypot(oy as f32);
            let r_dst = ((dx - ox) as f32).hypot((dy - oy) as f32);
            let dz_src = ((max_slope * r_src + 0.5 + 1e-6).floor() as i32).max(1);
            let dz_dst = ((max_slope * r_dst + 0.5 + 1e-6).floor() as i32).max(1);
            dlo = dlo.max(-dz_src).max(dz - dz_dst);
            dhi = dhi.min(dz_src).min(dz + dz_dst);
        }

        let known_source = ox == 0 && oy == 0 && 0 >= dlo && 0 <= dhi;
        let known_target = ox == dx && oy == dy && dz >= dlo && dz <= dhi;
        let need_primary =
            !known_source && !known_target && !seen_primary.contains(&(ox, oy, dlo, dhi));
        if need_primary {
            seen_primary.push((ox, oy, dlo, dhi));
        }

        let need_diag = ox != prev_ox && oy != prev_oy;
        if need_primary || need_diag {
            pool.push(StencilStep {
                ox: if need_primary { ox } else { i32::MIN },
                oy,
                dlo,
                dhi,
                diag_mode: u8::from(need_diag),
                diag_ax: prev_ox,
                diag_ay: oy,
                diag_bx: ox,
                diag_by: prev_oy,
            });
        }
        prev_ox = ox;
        prev_oy = oy;
    }
    (start, (pool.len() as u32 - start) as u16)
}

#[inline]
fn has_level(columns: &ColumnGrid<(i32, u32)>, x: i32, y: i32, z_lo: i32, z_hi: i32) -> bool {
    let Some(levels) = columns.get(x, y) else {
        return false;
    };
    if levels.len() <= 8 {
        levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi)
    } else {
        let pos = levels.partition_point(|&(z, _)| z < z_lo);
        pos < levels.len() && levels[pos].0 <= z_hi
    }
}

#[inline]
fn has_metric_corner(
    columns: &ColumnGrid<(i32, u32)>,
    x: i32,
    y: i32,
    a_idx: usize,
    b_idx: u32,
    m: MetricStep<'_>,
) -> bool {
    let Some(levels) = columns.get(x, y) else {
        return false;
    };
    levels
        .iter()
        .any(|&(_, c)| m.ok(a_idx, c) && m.ok(b_idx as usize, c))
}

#[inline]
fn has_level_metric(
    columns: &ColumnGrid<(i32, u32)>,
    x: i32,
    y: i32,
    band: (i32, i32),
    pair: (usize, u32),
    metric: Option<MetricStep<'_>>,
) -> bool {
    let Some(m) = metric else {
        return has_level(columns, x, y, band.0, band.1);
    };
    let Some(levels) = columns.get(x, y) else {
        return false;
    };
    levels
        .iter()
        .any(|&(z, c)| z >= band.0 && z <= band.1 && m.ok(pair.0, c) && m.ok(pair.1 as usize, c))
}

#[inline]
fn eval_stencil(
    cell_idx: usize,
    other: u32,
    cell: SurfaceCell,
    steps: &[StencilStep],
    columns: &ColumnGrid<(i32, u32)>,
    metric: Option<MetricStep<'_>>,
) -> bool {
    let pair = (cell_idx, other);
    for &s in steps {
        let band_lo = cell.z + s.dlo;
        let band_hi = cell.z + s.dhi;
        let band = (band_lo, band_hi);
        if s.ox != i32::MIN
            && !has_level_metric(
                columns,
                cell.x + s.ox,
                cell.y + s.oy,
                band,
                pair,
                metric,
            )
        {
            return false;
        }
        match s.diag_mode {
            1 => {
                if !(has_level_metric(
                    columns,
                    cell.x + s.diag_ax,
                    cell.y + s.diag_ay,
                    band,
                    pair,
                    metric,
                ) || has_level_metric(
                    columns,
                    cell.x + s.diag_bx,
                    cell.y + s.diag_by,
                    band,
                    pair,
                    metric,
                )) {
                    return false;
                }
            }
            2 => {
                if let Some(m) = metric {
                    if !(has_metric_corner(
                        columns,
                        cell.x + s.diag_ax,
                        cell.y + s.diag_ay,
                        cell_idx,
                        other,
                        m,
                    ) && has_metric_corner(
                        columns,
                        cell.x + s.diag_bx,
                        cell.y + s.diag_by,
                        cell_idx,
                        other,
                        m,
                    )) {
                        return false;
                    }
                } else if !(has_level(
                    columns,
                    cell.x + s.diag_ax,
                    cell.y + s.diag_ay,
                    band_lo,
                    band_hi,
                ) && has_level(
                    columns,
                    cell.x + s.diag_bx,
                    cell.y + s.diag_by,
                    band_lo,
                    band_hi,
                )) {
                    return false;
                }
            }
            _ => {}
        }
    }
    true
}

impl AdjacencySpec {
    pub(crate) fn new(config: GraphConfig) -> Self {
        let vertical = config.max_link_cells.max(1);
        let horizontal = config.horizontal_hop_cells.max(1);
        let max_rise = if config.max_step_cells > 0 {
            vertical.min(config.max_step_cells)
        } else {
            vertical
        };

        let mut stencils = Vec::new();

        let mut by_col_map = fast_map_with_capacity::<(i32, i32), Vec<RiseEntry>>(128);
        let ring_limit = max_rise.min(2);
        for rise in 1..=max_rise {
            let min_run = if config.max_slope > 0.0 {
                rise as f32 / config.max_slope
            } else {
                1.0
            };
            let reach = if rise <= ring_limit && config.max_slope > 0.0 {
                (min_run.ceil() as i32).max(horizontal)
            } else {
                horizontal
            };
            let max_run = if config.max_slope > 0.0 {
                (min_run + 1.15).max(horizontal as f32 * 1.42)
            } else {
                (reach as f32) * 1.42
            };
            for dx in -reach..=reach {
                for dy in -reach..=reach {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let run = (dx as f32).hypot(dy as f32);
                    let integer_slope_ok =
                        config.max_slope <= 0.0 || rise as f32 <= config.max_slope * run + 1e-6;
                    // On coarse PCD grids, a stair tread can span dz=1..=max_rise across
                    // dx=1 when straddling a voxel boundary; keep 1-cell metric steps gated
                    // by metric `surface_z` slope so `max_slope > 0.0` never disconnects stairs.
                    let metric_only_step = !integer_slope_ok
                        && rise <= max_rise
                        && config.max_slope > 0.0
                        && dx.abs() <= 1
                        && dy.abs() <= 1;
                    if !integer_slope_ok && !metric_only_step {
                        continue;
                    }
                    if !metric_only_step && run > max_run + 1e-6 {
                        continue;
                    }
                    let (pos_start, pos_len) =
                        compile_stencil(dx, dy, rise, config.max_slope, &mut stencils);
                    let (neg_start, neg_len) =
                        compile_stencil(dx, dy, -rise, config.max_slope, &mut stencils);
                    let entry = RiseEntry {
                        rise,
                        cost: run.hypot(rise as f32),
                        run,
                        metric_max_slope: if metric_only_step { config.max_slope } else { 0.0 },
                        pos_start,
                        pos_len,
                        neg_start,
                        neg_len,
                    };
                    by_col_map.entry((dx, dy)).or_default().push(entry);
                }
            }
        }
        let mut by_col: Vec<((i32, i32), Vec<RiseEntry>)> = by_col_map.into_iter().collect();
        // Sort by (dy, dx) so column lookups hit ColumnGrid's row-major (y * width + x) cache lines.
        by_col.sort_unstable_by_key(|&((dx, dy), _)| (dy, dx));
        let mut rise_columns = Vec::with_capacity(by_col.len());
        let mut rise_entries = Vec::new();
        for ((dx, dy), entries) in by_col {
            let entry_start = rise_entries.len() as u32;
            let entry_len = entries.len() as u16;
            rise_entries.extend(entries);
            rise_columns.push(RiseColumn {
                dx,
                dy,
                entry_start,
                entry_len,
            });
        }

        Self {
            max_rise,
            diag_cost: 1.0_f32.hypot(1.0),
            rise_columns,
            rise_entries,
            stencils,
        }
    }

    #[inline]
    fn stencil_slice(&self, start: u32, len: u16) -> &[StencilStep] {
        let s = start as usize;
        &self.stencils[s..s + len as usize]
    }

    #[inline]
    fn find_z(columns: &ColumnGrid<(i32, u32)>, x: i32, y: i32, z: i32) -> Option<u32> {
        let targets = columns.get(x, y)?;
        if targets.len() <= 8 {
            targets
                .iter()
                .find_map(|&(tz, other)| (tz == z).then_some(other))
        } else {
            targets
                .binary_search_by_key(&z, |&(tz, _)| tz)
                .ok()
                .map(|pos| targets[pos].1)
        }
    }

    /// Push exact flat (`dz == 0`) 8-neighbors in ascending `(x, y)` order.
    /// Since `base_hop == 1`, cardinal neighbors directly determine diagonal corner
    /// continuity without calling `eval_stencil`.
    #[inline]
    fn push_flat_neighbors(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let (x, y, z) = (cell.x, cell.y, cell.z);
        let flat = metric.filter(|m| m.check_flat);
        let filter_nb =
            |nb: Option<u32>| nb.filter(|&o| flat.is_none_or(|m| m.ok(cell_idx, o)));
        let xm = filter_nb(Self::find_z(columns, x - 1, y, z));
        let xp = filter_nb(Self::find_z(columns, x + 1, y, z));
        let ym = filter_nb(Self::find_z(columns, x, y - 1, z));
        let yp = filter_nb(Self::find_z(columns, x, y + 1, z));
        let diag = self.diag_cost;
        let push_diag =
            |out: &mut Vec<(u32, f32)>, dx: i32, dy: i32, c1: Option<u32>, c2: Option<u32>| {
                if let (Some(c1), Some(c2)) = (c1, c2) {
                    if let Some(o) = Self::find_z(columns, x + dx, y + dy, z) {
                        if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                            out.push((o, diag));
                        }
                    }
                } else if let Some(m) = metric {
                    if let Some(o) = Self::find_z(columns, x + dx, y + dy, z) {
                        if (!m.check_flat || m.ok(cell_idx, o))
                            && has_metric_corner(columns, x + dx, y, cell_idx, o, m)
                            && has_metric_corner(columns, x, y + dy, cell_idx, o, m)
                        {
                            out.push((o, diag));
                        }
                    }
                }
            };
        push_diag(out, -1, -1, xm, ym);
        if let Some(o) = xm {
            out.push((o, 1.0));
        }
        push_diag(out, -1, 1, xm, yp);
        if let Some(o) = ym {
            out.push((o, 1.0));
        }
        if let Some(o) = yp {
            out.push((o, 1.0));
        }
        push_diag(out, 1, -1, xp, ym);
        if let Some(o) = xp {
            out.push((o, 1.0));
        }
        push_diag(out, 1, 1, xp, yp);
    }

    #[inline]
    fn push_rise_for_col(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        col: RiseColumn,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let Some(targets) = columns.get(cell.x + col.dx, cell.y + col.dy) else {
            return;
        };
        let entries = &self.rise_entries
            [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
        for &(tz, other) in targets {
            let dz = tz - cell.z;
            if dz == 0 {
                continue;
            }
            let rise = dz.abs();
            if rise > self.max_rise || !metric_step_ok(cell_idx, other, metric) {
                continue;
            }
            for entry in entries {
                if entry.rise == rise {
                    if !entry.allows_metric_slope(cell_idx, other, metric) {
                        break;
                    }
                    let (s_start, s_len) = if dz > 0 {
                        (entry.pos_start, entry.pos_len)
                    } else {
                        (entry.neg_start, entry.neg_len)
                    };
                    if eval_stencil(
                        cell_idx,
                        other,
                        cell,
                        self.stencil_slice(s_start, s_len),
                        columns,
                        metric,
                    ) {
                        out.push((other, entry.cost));
                    }
                    break;
                }
            }
        }
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn fill_neighbors(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        all_flat: bool,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        self.push_flat_neighbors(cell_idx, cell, columns, metric, out);
        let flat_len = out.len();
        if !all_flat {
            for &col in &self.rise_columns {
                self.push_rise_for_col(cell_idx, cell, col, columns, metric, out);
            }
        }
        if !sorted_cells || out.len() > flat_len {
            out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
        }
    }

    pub(crate) fn neighbors_for_cell_metric(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        self.fill_neighbors(cell_idx, cell, columns, false, false, metric, out);
    }
}

pub(crate) fn build_adjacency_with_columns_metric(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    config: GraphConfig,
    metric: Option<MetricStep<'_>>,
) -> CsrAdjacency {
    if cells.is_empty() {
        return CsrAdjacency::empty(0);
    }
    let spec = AdjacencySpec::new(config);
    build_adjacency_with_spec_metric(cells, columns, &spec, metric)
}

type AdjChunk = (Vec<u32>, Vec<(u32, f32)>);

pub(crate) fn build_adjacency_with_spec_metric(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    spec: &AdjacencySpec,
    metric: Option<MetricStep<'_>>,
) -> CsrAdjacency {
    let n = cells.len();
    if n == 0 {
        return CsrAdjacency::empty(0);
    }
    let metric = metric.filter(|m| m.surface_z.len() == n && m.limit > 0.0);
    let z0 = cells[0].z;
    let all_flat = spec.rise_columns.is_empty() || cells.iter().all(|c| c.z == z0);
    let sorted_cells = cells.windows(2).all(|w| w[0] < w[1]);

    let threads = if n >= PARALLEL_THRESHOLD_CELLS {
        std::thread::available_parallelism()
            .map_or(1, |p| p.get())
            .min(MAX_THREADS)
            .min(n / 2048)
            .max(1)
    } else {
        1
    };

    if threads <= 1 {
        let mut offsets = Vec::with_capacity(n + 1);
        let mut edges = Vec::with_capacity(n.saturating_mul(10));
        let mut scratch = Vec::with_capacity(32);
        offsets.push(0u32);
        for (cell_idx, &cell) in cells.iter().enumerate() {
            spec.fill_neighbors(
                cell_idx,
                cell,
                columns,
                all_flat,
                sorted_cells,
                metric,
                &mut scratch,
            );
            edges.extend_from_slice(&scratch);
            offsets.push(edges.len() as u32);
        }
        return CsrAdjacency { offsets, edges };
    }

    let chunk_size = n.div_ceil(threads);
    let chunk_results: Vec<AdjChunk> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for (chunk_i, chunk) in cells.chunks(chunk_size).enumerate() {
            let base_idx = chunk_i * chunk_size;
            handles.push(scope.spawn(move || {
                let mut counts = Vec::with_capacity(chunk.len());
                let mut local_edges = Vec::with_capacity(chunk.len().saturating_mul(10));
                let mut scratch = Vec::with_capacity(32);
                for (offset, &cell) in chunk.iter().enumerate() {
                    spec.fill_neighbors(
                        base_idx + offset,
                        cell,
                        columns,
                        all_flat,
                        sorted_cells,
                        metric,
                        &mut scratch,
                    );
                    local_edges.extend_from_slice(&scratch);
                    counts.push(scratch.len() as u32);
                }
                (counts, local_edges)
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("adjacency worker panicked"))
            .collect()
    });

    let total_edges: usize = chunk_results.iter().map(|(_, e)| e.len()).sum();
    let mut offsets = Vec::with_capacity(n + 1);
    let mut edges = Vec::with_capacity(total_edges);
    offsets.push(0u32);
    let mut running = 0u32;
    for (counts, local_edges) in chunk_results {
        for c in counts {
            running += c;
            offsets.push(running);
        }
        edges.extend_from_slice(&local_edges);
    }
    CsrAdjacency { offsets, edges }
}
