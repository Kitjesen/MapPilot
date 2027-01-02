use crate::fast_grid::{
    compute_workers, compute_workers_smt, fast_map_with_capacity, parallel_map_workers, ColumnGrid,
    DenseSlot,
};
use crate::{GraphConfig, SurfaceCell};

#[derive(Clone, Copy)]
pub(crate) struct MetricStep<'a> {
    pub(crate) surface_z: &'a [f32],
    pub(crate) limit: f32,
    pub(crate) check_flat: bool,
    pub(crate) resolution: f32,
}

impl<'a> MetricStep<'a> {
    #[inline]
    pub(crate) fn check_flat_for(limit: f32, resolution: f64) -> bool {
        limit > 0.0 && resolution.is_finite() && resolution > f64::from(limit) - 1e-6
    }

    #[inline]
    pub(crate) fn new(surface_z: &'a [f32], limit: f32, resolution: f64) -> Option<Self> {
        Self::from_flag(surface_z, limit, Self::check_flat_for(limit, resolution), resolution)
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
        let res = if resolution.is_finite() && resolution > 1e-4 { resolution as f32 } else { 0.20 };
        Some(Self { surface_z, limit, check_flat, resolution: res })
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

/// Compact SoA CSR adjacency storing separate `targets: Vec<u32>` and `costs: Vec<f32>`
/// arrays so topology-only traversals (`prune`, `eligible`, `mark_blocked`, `coverage`,
/// non-boundary edges) touch half the cache bandwidth.
#[derive(Clone, Debug, Default)]
pub(crate) struct CsrAdjacency {
    offsets: Vec<u32>,
    targets: Vec<u32>,
    costs: Vec<f32>,
}

impl CsrAdjacency {
    pub(crate) fn from_parts_soa(offsets: Vec<u32>, targets: Vec<u32>, costs: Vec<f32>) -> Self {
        debug_assert_eq!(targets.len(), costs.len());
        Self {
            offsets,
            targets,
            costs,
        }
    }

    pub(crate) fn empty(num_cells: usize) -> Self {
        Self {
            offsets: vec![0; num_cells + 1],
            targets: Vec::new(),
            costs: Vec::new(),
        }
    }

    #[inline]
    pub(crate) fn edge_count(&self) -> usize {
        self.targets.len()
    }

    #[inline(always)]
    pub(crate) fn targets(&self, index: usize) -> &[u32] {
        let start = self.offsets[index] as usize;
        let end = self.offsets[index + 1] as usize;
        &self.targets[start..end]
    }

    #[inline(always)]
    pub(crate) fn neighbors_slices(&self, index: usize) -> (&[u32], &[f32]) {
        let start = self.offsets[index] as usize;
        let end = self.offsets[index + 1] as usize;
        (&self.targets[start..end], &self.costs[start..end])
    }

    /// Compact and remap CSR edges in-place for a strictly increasing subset `new_to_old`
    /// (`new_start <= old_start` always holds, avoiding multi-MB allocations and page faults).
    pub(crate) fn compact_remap_in_place(&mut self, new_to_old: &[u32], old_to_new: &[u32]) {
        let kept = new_to_old.len();
        let mut new_offsets = Vec::with_capacity(kept + 1);
        new_offsets.push(0u32);
        let mut write = 0usize;
        for &old_u32 in new_to_old {
            let old = old_u32 as usize;
            let start = self.offsets[old] as usize;
            let end = self.offsets[old + 1] as usize;
            let len = end - start;
            debug_assert!(write <= start);
            if len > 0 {
                if write != start {
                    self.costs.copy_within(start..end, write);
                }
                for k in 0..len {
                    self.targets[write + k] = old_to_new[self.targets[start + k] as usize];
                }
                write += len;
            }
            new_offsets.push(write as u32);
        }
        self.targets.truncate(write);
        self.costs.truncate(write);
        self.offsets = new_offsets;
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
    /// Direct O(1) index into `rise_entries` for `rise in 1..=4` (`u32::MAX` if absent).
    rise_idx: [u32; 4],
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

#[inline(always)]
fn has_level(columns: &ColumnGrid<(i32, u32)>, x: i32, y: i32, z_lo: i32, z_hi: i32) -> bool {
    columns.has_level_in_band(x, y, z_lo, z_hi)
}

#[inline(always)]
fn has_metric_corner(
    columns: &ColumnGrid<(i32, u32)>,
    x: i32,
    y: i32,
    a_idx: usize,
    b_idx: u32,
    m: MetricStep<'_>,
) -> bool {
    columns.any_entry(x, y, |_, c| m.ok(a_idx, c) && m.ok(b_idx as usize, c))
}

#[inline(always)]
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
    columns.any_entry(x, y, |z, c| {
        z >= band.0 && z <= band.1 && m.ok(pair.0, c) && m.ok(pair.1 as usize, c)
    })
}

#[inline(always)]
fn dense_has_level(
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    slot_idx: usize,
    z_lo: i32,
    z_hi: i32,
) -> bool {
    let s = slots[slot_idx];
    if s.len == 0 {
        return false;
    }
    if s.inline_z != i16::MIN {
        let z = i32::from(s.inline_z);
        return z >= z_lo && z <= z_hi;
    }
    let levels = &values[s.start as usize..s.start as usize + s.len as usize];
    if levels.len() <= 8 {
        levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi)
    } else {
        let pos = levels.partition_point(|&(z, _)| z < z_lo);
        pos < levels.len() && levels[pos].0 <= z_hi
    }
}

#[inline(always)]
fn dense_has_metric_corner_bounds(
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    slot_idx: usize,
    surface_z: &[f32],
    z_m_lo: f32,
    z_m_hi: f32,
) -> bool {
    let s = slots[slot_idx];
    if s.len == 0 {
        return false;
    }
    if s.inline_z != i16::MIN {
        let zc = surface_z[s.start as usize];
        return zc >= z_m_lo && zc <= z_m_hi;
    }
    let start = s.start as usize;
    values[start..start + s.len as usize].iter().any(|&(_, c)| {
        let zc = surface_z[c as usize];
        zc >= z_m_lo && zc <= z_m_hi
    })
}

#[inline(always)]
fn dense_has_level_metric_bounds(
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    slot_idx: usize,
    z_lo: i32,
    z_hi: i32,
    surface_z: &[f32],
    z_m_lo: f32,
    z_m_hi: f32,
) -> bool {
    let s = slots[slot_idx];
    if s.len == 0 {
        return false;
    }
    if s.inline_z != i16::MIN {
        let z = i32::from(s.inline_z);
        if z < z_lo || z > z_hi {
            return false;
        }
        let zc = surface_z[s.start as usize];
        return zc >= z_m_lo && zc <= z_m_hi;
    }
    let start = s.start as usize;
    values[start..start + s.len as usize].iter().any(|&(z, c)| {
        if z < z_lo || z > z_hi {
            return false;
        }
        let zc = surface_z[c as usize];
        zc >= z_m_lo && zc <= z_m_hi
    })
}

/// Dense grid pre-resolved stencil step with flat slot offsets (zero multiplies in hot loop).
#[derive(Clone, Copy, Debug)]
struct DenseStencilStep {
    /// Primary flat slot offset relative to `base`; `isize::MIN` skips primary.
    primary_off: isize,
    dlo: i32,
    dhi: i32,
    diag_mode: u8,
    diag_a_off: isize,
    diag_b_off: isize,
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn eval_stencil_dense_metric(
    cell_z: i32,
    base: usize,
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    steps: &[DenseStencilStep],
    surface_z: &[f32],
    z_m_lo: f32,
    z_m_hi: f32,
) -> bool {
    let base_i = base as isize;
    for &s in steps {
        let z_lo = cell_z + s.dlo;
        let z_hi = cell_z + s.dhi;
        if s.primary_off != isize::MIN {
            let slot_idx = (base_i + s.primary_off) as usize;
            if !dense_has_level_metric_bounds(
                slots, values, slot_idx, z_lo, z_hi, surface_z, z_m_lo, z_m_hi,
            ) {
                return false;
            }
        }
        let ok = match s.diag_mode {
            1 => {
                dense_has_level_metric_bounds(
                    slots,
                    values,
                    (base_i + s.diag_a_off) as usize,
                    z_lo,
                    z_hi,
                    surface_z,
                    z_m_lo,
                    z_m_hi,
                ) || dense_has_level_metric_bounds(
                    slots,
                    values,
                    (base_i + s.diag_b_off) as usize,
                    z_lo,
                    z_hi,
                    surface_z,
                    z_m_lo,
                    z_m_hi,
                )
            }
            2 => {
                dense_has_metric_corner_bounds(
                    slots,
                    values,
                    (base_i + s.diag_a_off) as usize,
                    surface_z,
                    z_m_lo,
                    z_m_hi,
                ) && dense_has_metric_corner_bounds(
                    slots,
                    values,
                    (base_i + s.diag_b_off) as usize,
                    surface_z,
                    z_m_lo,
                    z_m_hi,
                )
            }
            _ => true,
        };
        if !ok {
            return false;
        }
    }
    true
}

#[inline(always)]
fn eval_stencil_dense_grid(
    cell_z: i32,
    base: usize,
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    steps: &[DenseStencilStep],
) -> bool {
    let base_i = base as isize;
    for &s in steps {
        let z_lo = cell_z + s.dlo;
        let z_hi = cell_z + s.dhi;
        if s.primary_off != isize::MIN {
            let slot_idx = (base_i + s.primary_off) as usize;
            if !dense_has_level(slots, values, slot_idx, z_lo, z_hi) {
                return false;
            }
        }
        let ok = match s.diag_mode {
            1 => {
                dense_has_level(slots, values, (base_i + s.diag_a_off) as usize, z_lo, z_hi)
                    || dense_has_level(slots, values, (base_i + s.diag_b_off) as usize, z_lo, z_hi)
            }
            2 => {
                dense_has_level(slots, values, (base_i + s.diag_a_off) as usize, z_lo, z_hi)
                    && dense_has_level(slots, values, (base_i + s.diag_b_off) as usize, z_lo, z_hi)
            }
            _ => true,
        };
        if !ok {
            return false;
        }
    }
    true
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
        let band = (cell.z + s.dlo, cell.z + s.dhi);
        if s.ox != i32::MIN
            && !has_level_metric(columns, cell.x + s.ox, cell.y + s.oy, band, pair, metric)
        {
            return false;
        }
        let corner_ok = |ox: i32, oy: i32, mode2: bool| -> bool {
            let (cx, cy) = (cell.x + ox, cell.y + oy);
            if mode2 {
                match metric {
                    Some(m) => has_metric_corner(columns, cx, cy, cell_idx, other, m),
                    None => has_level(columns, cx, cy, band.0, band.1),
                }
            } else {
                has_level_metric(columns, cx, cy, band, pair, metric)
            }
        };
        let ok = match s.diag_mode {
            1 => corner_ok(s.diag_ax, s.diag_ay, false) || corner_ok(s.diag_bx, s.diag_by, false),
            2 => corner_ok(s.diag_ax, s.diag_ay, true) && corner_ok(s.diag_bx, s.diag_by, true),
            _ => true,
        };
        if !ok {
            return false;
        }
    }
    true
}

impl AdjacencySpec {
    pub(crate) fn new(config: GraphConfig) -> Self {
        let horizontal = config.horizontal_hop_cells.max(1);
        let max_rise = config.effective_max_step();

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
            let mut rise_idx = [u32::MAX; 4];
            for (off, e) in entries.iter().enumerate() {
                if (1..=4).contains(&e.rise) {
                    rise_idx[(e.rise - 1) as usize] = entry_start + off as u32;
                }
            }
            rise_entries.extend(entries);
            rise_columns.push(RiseColumn {
                dx,
                dy,
                entry_start,
                entry_len,
                rise_idx,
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
        let find_z = |qx, qy| columns.find_index(SurfaceCell::new(qx, qy, z)).map(|i| i as u32);
        let filter_nb = |nb: Option<u32>| nb.filter(|&o| flat.is_none_or(|m| m.ok(cell_idx, o)));
        let xm = filter_nb(find_z(x - 1, y));
        let xp = filter_nb(find_z(x + 1, y));
        let ym = filter_nb(find_z(x, y - 1));
        let yp = filter_nb(find_z(x, y + 1));
        let diag = self.diag_cost;
        let push_diag =
            |out: &mut Vec<(u32, f32)>, dx: i32, dy: i32, c1: Option<u32>, c2: Option<u32>| {
                let Some(o) = find_z(x + dx, y + dy) else {
                    return;
                };
                let ok = match (c1, c2) {
                    (Some(c1), Some(c2)) => diag_flat_ok(cell_idx, o, c1, c2, flat),
                    _ => metric.is_some_and(|m| {
                        (!m.check_flat || m.ok(cell_idx, o))
                            && has_metric_corner(columns, x + dx, y, cell_idx, o, m)
                            && has_metric_corner(columns, x, y + dy, cell_idx, o, m)
                    }),
                };
                if ok {
                    out.push((o, diag));
                }
            };
        let push_card = |out: &mut Vec<(u32, f32)>, nb: Option<u32>| {
            if let Some(o) = nb {
                out.push((o, 1.0));
            }
        };
        push_diag(out, -1, -1, xm, ym);
        push_card(out, xm);
        push_diag(out, -1, 1, xm, yp);
        push_card(out, ym);
        push_card(out, yp);
        push_diag(out, 1, -1, xp, ym);
        push_card(out, xp);
        push_diag(out, 1, 1, xp, yp);
    }

    #[inline(always)]
    fn find_rise_entry(&self, col: RiseColumn, rise: i32) -> Option<RiseEntry> {
        if (1..=4).contains(&rise) {
            let idx = col.rise_idx[(rise - 1) as usize];
            return (idx != u32::MAX).then(|| self.rise_entries[idx as usize]);
        }
        let entries = &self.rise_entries
            [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
        entries.iter().copied().find(|e| e.rise == rise)
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn push_rise_target_dense(
        &self,
        cell_idx: usize,
        cell_z: i32,
        src_z_m: f32,
        base: usize,
        slots: &[DenseSlot],
        values: &[(i32, u32)],
        dense_stencils: &[DenseStencilStep],
        col: RiseColumn,
        dz: i32,
        rise: i32,
        other: u32,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let Some(entry) = self.find_rise_entry(col, rise) else {
            return;
        };
        let (s_start, s_len) = if dz > 0 {
            (entry.pos_start as usize, entry.pos_len as usize)
        } else {
            (entry.neg_start as usize, entry.neg_len as usize)
        };
        let steps = &dense_stencils[s_start..s_start + s_len];
        let ok = if let Some(m) = metric {
            let dst_z_m = m.surface_z[other as usize];
            let dz_m = (dst_z_m - src_z_m).abs();
            if dz_m > m.limit + 1e-4 {
                return;
            }
            if entry.metric_max_slope > 0.0
                && dz_m > entry.metric_max_slope * (entry.run * m.resolution).max(0.28) + 0.02
            {
                return;
            }
            let tol = m.limit + 1e-4;
            let z_m_lo = src_z_m.max(dst_z_m) - tol;
            let z_m_hi = src_z_m.min(dst_z_m) + tol;
            eval_stencil_dense_metric(
                cell_z,
                base,
                slots,
                values,
                steps,
                m.surface_z,
                z_m_lo,
                z_m_hi,
            )
        } else {
            if entry.metric_max_slope > 0.0 {
                return;
            }
            let _ = cell_idx;
            eval_stencil_dense_grid(cell_z, base, slots, values, steps)
        };
        if ok {
            out.push((other, entry.cost));
        }
    }

    #[inline(always)]
    fn push_rise_target(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        col: RiseColumn,
        dz: i32,
        rise: i32,
        other: u32,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let entries = &self.rise_entries
            [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
        if let Some(entry) = entries.iter().find(|e| e.rise == rise) {
            if !entry.allows_metric_slope(cell_idx, other, metric) {
                return;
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
        }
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
        for &(tz, other) in targets {
            let dz = tz - cell.z;
            let rise = dz.abs();
            if dz == 0 || rise > self.max_rise || !metric_step_ok(cell_idx, other, metric) {
                continue;
            }
            self.push_rise_target(cell_idx, cell, col, dz, rise, other, columns, metric, out);
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn push_flat_neighbors_dense(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        base: usize,
        width: usize,
        slots: &[DenseSlot],
        values: &[(i32, u32)],
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let (x, y, z) = (cell.x, cell.y, cell.z);
        let flat = metric.filter(|m| m.check_flat);
        let find_slot_z = |slot_idx: usize| -> Option<u32> {
            let s = slots[slot_idx];
            if s.len == 0 {
                return None;
            }
            if s.inline_z != i16::MIN {
                return (i32::from(s.inline_z) == z).then_some(s.start);
            }
            let levels = &values[s.start as usize..s.start as usize + s.len as usize];
            if levels.len() <= 8 {
                levels.iter().find_map(|&(lz, idx)| (lz == z).then_some(idx))
            } else {
                levels
                    .binary_search_by_key(&z, |&(lz, _)| lz)
                    .ok()
                    .map(|pos| levels[pos].1)
            }
        };
        let filter_nb = |nb: Option<u32>| nb.filter(|&o| flat.is_none_or(|m| m.ok(cell_idx, o)));
        let xm = filter_nb(find_slot_z(base - 1));
        let xp = filter_nb(find_slot_z(base + 1));
        let ym = filter_nb(find_slot_z(base - width));
        let yp = filter_nb(find_slot_z(base + width));
        let diag = self.diag_cost;
        let push_diag = |out: &mut Vec<(u32, f32)>,
                         slot_idx: usize,
                         dx: i32,
                         dy: i32,
                         c1: Option<u32>,
                         c2: Option<u32>| {
            let Some(o) = find_slot_z(slot_idx) else {
                return;
            };
            let ok = match (c1, c2) {
                (Some(c1), Some(c2)) => diag_flat_ok(cell_idx, o, c1, c2, flat),
                _ => metric.is_some_and(|m| {
                    (!m.check_flat || m.ok(cell_idx, o))
                        && has_metric_corner(columns, x + dx, y, cell_idx, o, m)
                        && has_metric_corner(columns, x, y + dy, cell_idx, o, m)
                }),
            };
            if ok {
                out.push((o, diag));
            }
        };
        let push_card = |out: &mut Vec<(u32, f32)>, nb: Option<u32>| {
            if let Some(o) = nb {
                out.push((o, 1.0));
            }
        };
        push_diag(out, base - width - 1, -1, -1, xm, ym);
        push_card(out, xm);
        push_diag(out, base + width - 1, -1, 1, xm, yp);
        push_card(out, ym);
        push_card(out, yp);
        push_diag(out, base - width + 1, 1, -1, xp, ym);
        push_card(out, xp);
        push_diag(out, base + width + 1, 1, 1, xp, yp);
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn fill_neighbors_dense(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        base: usize,
        width: usize,
        slots: &[DenseSlot],
        values: &[(i32, u32)],
        rise_offsets: &[isize],
        dense_stencils: &[DenseStencilStep],
        columns: &ColumnGrid<(i32, u32)>,
        all_flat: bool,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        self.push_flat_neighbors_dense(
            cell_idx, cell, base, width, slots, values, columns, metric, out,
        );
        let flat_len = out.len();
        if !all_flat {
            let max_rise = self.max_rise;
            let src_z_m = metric.map_or(0.0_f32, |m| m.surface_z[cell_idx]);
            for (&col, &off) in self.rise_columns.iter().zip(rise_offsets) {
                let s = slots[(base as isize + off) as usize];
                if s.len == 0 {
                    continue;
                }
                if s.inline_z != i16::MIN {
                    let dz = i32::from(s.inline_z) - cell.z;
                    let rise = dz.abs();
                    if dz == 0 || rise > max_rise {
                        continue;
                    }
                    self.push_rise_target_dense(
                        cell_idx,
                        cell.z,
                        src_z_m,
                        base,
                        slots,
                        values,
                        dense_stencils,
                        col,
                        dz,
                        rise,
                        s.start,
                        metric,
                        out,
                    );
                } else {
                    let start = s.start as usize;
                    let targets = &values[start..start + s.len as usize];
                    for &(tz, other) in targets {
                        let dz = tz - cell.z;
                        let rise = dz.abs();
                        if dz == 0 || rise > max_rise {
                            continue;
                        }
                        self.push_rise_target_dense(
                            cell_idx,
                            cell.z,
                            src_z_m,
                            base,
                            slots,
                            values,
                            dense_stencils,
                            col,
                            dz,
                            rise,
                            other,
                            metric,
                            out,
                        );
                    }
                }
            }
        }
        if !sorted_cells || out.len() > flat_len {
            out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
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

    let dense = columns.dense_parts();
    let max_reach = spec
        .rise_columns
        .iter()
        .map(|c| c.dx.abs().max(c.dy.abs()))
        .max()
        .unwrap_or(1)
        .max(1);
    let rise_offsets: Vec<isize> = dense.map_or_else(Vec::new, |(_, _, width, _, _, _)| {
        spec.rise_columns
            .iter()
            .map(|c| (c.dy as isize) * (width as isize) + (c.dx as isize))
            .collect()
    });
    let dense_stencils: Vec<DenseStencilStep> = dense.map_or_else(Vec::new, |(_, _, width, _, _, _)| {
        let w = width as isize;
        spec.stencils
            .iter()
            .map(|s| DenseStencilStep {
                primary_off: if s.ox != i32::MIN {
                    (s.oy as isize) * w + (s.ox as isize)
                } else {
                    isize::MIN
                },
                dlo: s.dlo,
                dhi: s.dhi,
                diag_mode: s.diag_mode,
                diag_a_off: (s.diag_ay as isize) * w + (s.diag_ax as isize),
                diag_b_off: (s.diag_by as isize) * w + (s.diag_bx as isize),
            })
            .collect()
    });
    let rise_offsets_ref = rise_offsets.as_slice();
    let dense_stencils_ref = dense_stencils.as_slice();

    let fill_range = |start: usize,
                      end: usize,
                      degs: &mut Vec<u32>,
                      targets: &mut Vec<u32>,
                      costs: &mut Vec<f32>| {
        let mut scratch = Vec::with_capacity(32);
        if let Some((min_x, min_y, width, height, slots, values)) = dense {
            let x_hi = width as i32 - max_reach;
            let y_hi = height as i32 - max_reach;
            for cell_idx in start..end {
                let cell = cells[cell_idx];
                let lx = cell.x - min_x;
                let ly = cell.y - min_y;
                if lx >= max_reach && lx < x_hi && ly >= max_reach && ly < y_hi {
                    let base = (ly as usize) * width + (lx as usize);
                    spec.fill_neighbors_dense(
                        cell_idx,
                        cell,
                        base,
                        width,
                        slots,
                        values,
                        rise_offsets_ref,
                        dense_stencils_ref,
                        columns,
                        all_flat,
                        sorted_cells,
                        metric,
                        &mut scratch,
                    );
                } else {
                    spec.fill_neighbors(
                        cell_idx,
                        cell,
                        columns,
                        all_flat,
                        sorted_cells,
                        metric,
                        &mut scratch,
                    );
                }
                for &(nb, cost) in &scratch {
                    targets.push(nb);
                    costs.push(cost);
                }
                degs.push(scratch.len() as u32);
            }
        } else {
            for cell_idx in start..end {
                spec.fill_neighbors(
                    cell_idx,
                    cells[cell_idx],
                    columns,
                    all_flat,
                    sorted_cells,
                    metric,
                    &mut scratch,
                );
                for &(nb, cost) in &scratch {
                    targets.push(nb);
                    costs.push(cost);
                }
                degs.push(scratch.len() as u32);
            }
        }
    };

    let workers = if n >= 32_768 {
        compute_workers_smt()
    } else if n >= 4_096 {
        compute_workers()
    } else {
        1
    };
    if workers <= 1 {
        let mut offsets = Vec::with_capacity(n + 1);
        let mut targets = Vec::with_capacity(n.saturating_mul(10));
        let mut costs = Vec::with_capacity(n.saturating_mul(10));
        let mut degs = Vec::with_capacity(n);
        fill_range(0, n, &mut degs, &mut targets, &mut costs);
        offsets.push(0u32);
        let mut acc = 0u32;
        for d in degs {
            acc += d;
            offsets.push(acc);
        }
        return CsrAdjacency { offsets, targets, costs };
    }

    let num_chunks = (workers * 4).min(n.div_ceil(512)).max(workers);
    let chunk_size = n.div_ceil(num_chunks);
    let next_chunk = std::sync::atomic::AtomicUsize::new(0);
    let next_ref = &next_chunk;
    let fill_ref = &fill_range;
    let mut parts: Vec<(usize, Vec<u32>, Vec<u32>, Vec<f32>)> =
        parallel_map_workers(workers, |_, _| {
            let mut local = Vec::new();
            loop {
                let cid = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if cid >= num_chunks {
                    break;
                }
                let start = cid * chunk_size;
                if start >= n {
                    break;
                }
                let end = (start + chunk_size).min(n);
                let len = end - start;
                let mut degs = Vec::with_capacity(len);
                let mut targets = Vec::with_capacity(len.saturating_mul(10));
                let mut costs = Vec::with_capacity(len.saturating_mul(10));
                fill_ref(start, end, &mut degs, &mut targets, &mut costs);
                local.push((cid, degs, targets, costs));
            }
            local
        })
        .into_iter()
        .flatten()
        .collect();
    parts.sort_unstable_by_key(|p| p.0);
    let total_edges: usize = parts.iter().map(|p| p.2.len()).sum();
    let mut offsets = Vec::with_capacity(n + 1);
    let mut targets = Vec::with_capacity(total_edges);
    let mut costs = Vec::with_capacity(total_edges);
    offsets.push(0u32);
    let mut acc = 0u32;
    for (_, degs, part_targets, part_costs) in parts {
        for d in degs {
            acc += d;
            offsets.push(acc);
        }
        targets.extend_from_slice(&part_targets);
        costs.extend_from_slice(&part_costs);
    }
    CsrAdjacency { offsets, targets, costs }
}

#[cfg(test)]
mod tests {
    use super::*;

    impl CsrAdjacency {
        #[inline]
        pub(crate) fn len(&self) -> usize {
            self.offsets.len().saturating_sub(1)
        }

        #[inline]
        pub(crate) fn has_edge(&self, from: usize, to: u32) -> bool {
            let links = self.targets(from);
            if links.len() <= 16 {
                links.contains(&to)
            } else {
                links.binary_search(&to).is_ok()
            }
        }
    }

    impl AdjacencySpec {
        fn neighbors_for_cell(
            &self,
            cell: SurfaceCell,
            columns: &ColumnGrid<(i32, u32)>,
            out: &mut Vec<(u32, f32)>,
        ) {
            self.neighbors_for_cell_metric(0, cell, columns, None, out);
        }

        fn are_adjacent(
            &self,
            a: SurfaceCell,
            b: SurfaceCell,
            columns: &ColumnGrid<(i32, u32)>,
        ) -> bool {
            self.are_adjacent_metric(0, 0, a, b, columns, None)
        }

        fn are_adjacent_metric(
            &self,
            a_idx: usize,
            b_idx: usize,
            a: SurfaceCell,
            b: SurfaceCell,
            columns: &ColumnGrid<(i32, u32)>,
            metric: Option<MetricStep<'_>>,
        ) -> bool {
            let (dx, dy, dz) = (b.x - a.x, b.y - a.y, b.z - a.z);
            if dx == 0 && dy == 0 {
                return false;
            }
            if dz == 0 {
                let (adx, ady) = (dx.abs(), dy.abs());
                if adx > 1 || ady > 1 {
                    return false;
                }
                if metric.filter(|m| m.check_flat).is_some_and(|m| !m.ok(a_idx, b_idx as u32)) {
                    return false;
                }
                if adx == 0 || ady == 0 {
                    return true;
                }
                return match metric {
                    Some(m) => {
                        has_metric_corner(columns, a.x + dx, a.y, a_idx, b_idx as u32, m)
                            && has_metric_corner(columns, a.x, a.y + dy, a_idx, b_idx as u32, m)
                    }
                    None => {
                        has_level(columns, a.x + dx, a.y, a.z, a.z)
                            && has_level(columns, a.x, a.y + dy, a.z, a.z)
                    }
                };
            }
            let rise = dz.abs();
            if rise > self.max_rise || !metric_step_ok(a_idx, b_idx as u32, metric) {
                return false;
            }
            let Ok(col_idx) = self.rise_columns.binary_search_by_key(&(dy, dx), |c| (c.dy, c.dx)) else {
                return false;
            };
            let col = self.rise_columns[col_idx];
            let entries = &self.rise_entries
                [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
            let Some(off) = entries.iter().find(|e| e.rise == rise) else {
                return false;
            };
            if !off.allows_metric_slope(a_idx, b_idx as u32, metric) {
                return false;
            }
            let (start, len) = if dz > 0 { (off.pos_start, off.pos_len) } else { (off.neg_start, off.neg_len) };
            eval_stencil(a_idx, b_idx as u32, a, self.stencil_slice(start, len), columns, metric)
        }
    }

    pub(crate) fn build_adjacency(cells: &[SurfaceCell], config: GraphConfig) -> CsrAdjacency {
        let columns = ColumnGrid::from_sorted_indexed(cells);
        build_adjacency_with_columns(cells, &columns, config)
    }

    pub(crate) fn build_adjacency_with_columns(
        cells: &[SurfaceCell],
        columns: &ColumnGrid<(i32, u32)>,
        config: GraphConfig,
    ) -> CsrAdjacency {
        build_adjacency_with_columns_metric(cells, columns, config, None)
    }

    const FLAT_DIRS: [(i32, i32); 8] = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-1, -1),
        (-1, 1),
        (1, -1),
        (1, 1),
    ];

    fn reference_build_adjacency(
        cells: &[SurfaceCell],
        columns: &ColumnGrid<(i32, u32)>,
        config: GraphConfig,
    ) -> Vec<Vec<(u32, f32)>> {
        let mut adjacency = vec![Vec::<(u32, f32)>::new(); cells.len()];
        let vertical = config.max_link_cells.max(1);
        let horizontal = config.horizontal_hop_cells.max(1);
        let base_hop = 1;
        let max_rise = if config.max_step_cells > 0 {
            vertical.min(config.max_step_cells)
        } else {
            vertical
        };
        let has_lvl = |x: i32, y: i32, z_lo: i32, z_hi: i32| {
            columns
                .get(x, y)
                .is_some_and(|levels| levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi))
        };
        let line_continuous = |x: i32, y: i32, z: i32, dx: i32, dy: i32, dz: i32| {
            let z_lo = z.min(z + dz);
            let z_hi = z.max(z + dz);
            let steps = dx.abs().max(dy.abs());
            if steps <= 1 {
                return dx == 0
                    || dy == 0
                    || (has_lvl(x + dx, y, z_lo, z_hi) && has_lvl(x, y + dy, z_lo, z_hi));
            }
            let samples = steps * 2;
            let mut prev_x = x;
            let mut prev_y = y;
            for k in 1..samples {
                let t = k as f32 / samples as f32;
                let mx = x + (dx as f32 * t).round() as i32;
                let my = y + (dy as f32 * t).round() as i32;
                let z_mid = z + (dz as f32 * t).round() as i32;
                let mut band_lo = z_lo.max(z_mid - 1);
                let mut band_hi = z_hi.min(z_mid + 1);
                let ox = mx - x;
                let oy = my - y;
                if config.max_slope > 0.0 && (ox != 0 || oy != 0) && (ox != dx || oy != dy) {
                    let r_src = (ox as f32).hypot(oy as f32);
                    let r_dst = ((dx - ox) as f32).hypot((dy - oy) as f32);
                    let dz_src = ((config.max_slope * r_src + 0.5 + 1e-6).floor() as i32).max(1);
                    let dz_dst = ((config.max_slope * r_dst + 0.5 + 1e-6).floor() as i32).max(1);
                    band_lo = band_lo.max(z - dz_src).max(z + dz - dz_dst);
                    band_hi = band_hi.min(z + dz_src).min(z + dz + dz_dst);
                }
                if !has_lvl(mx, my, band_lo, band_hi) {
                    return false;
                }
                if mx != prev_x
                    && my != prev_y
                    && !(has_lvl(prev_x, my, band_lo, band_hi)
                        || has_lvl(mx, prev_y, band_lo, band_hi))
                {
                    return false;
                }
                prev_x = mx;
                prev_y = my;
            }
            true
        };
        let mut flat_offsets = Vec::new();
        for &(dx, dy) in &FLAT_DIRS {
            for hop in 1..=base_hop {
                let ox = dx * hop;
                let oy = dy * hop;
                flat_offsets.push((ox, oy, (ox as f32).hypot(oy as f32)));
            }
        }
        let mut rise_rings = Vec::new();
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
            let mut offsets = Vec::new();
            for dx in -reach..=reach {
                for dy in -reach..=reach {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let run = (dx as f32).hypot(dy as f32);
                    if config.max_slope > 0.0 && rise as f32 > config.max_slope * run + 1e-6 {
                        continue;
                    }
                    if run > max_run + 1e-6 {
                        continue;
                    }
                    offsets.push((dx, dy, run.hypot(rise as f32)));
                }
            }
            if !offsets.is_empty() {
                rise_rings.push((rise, offsets));
            }
        }
        for (index, &cell) in cells.iter().enumerate() {
            let links = &mut adjacency[index];
            for &(dx, dy, cost) in &flat_offsets {
                let Some(targets) = columns.get(cell.x + dx, cell.y + dy) else {
                    continue;
                };
                for &(tz, other) in targets {
                    if tz == cell.z && line_continuous(cell.x, cell.y, cell.z, dx, dy, 0) {
                        links.push((other, cost));
                    }
                }
            }
            for (rise, offsets) in &rise_rings {
                for &(dx, dy, cost) in offsets {
                    let Some(targets) = columns.get(cell.x + dx, cell.y + dy) else {
                        continue;
                    };
                    for &(tz, other) in targets {
                        let dz = tz - cell.z;
                        if dz.abs() == *rise && line_continuous(cell.x, cell.y, cell.z, dx, dy, dz) {
                            links.push((other, cost));
                        }
                    }
                }
            }
            links.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
        }
        adjacency
    }

    #[test]
    fn csr_and_on_the_fly_spec_match_reference_bit_for_bit() {
        // Multi-floor + ramp + partial corner cutouts + diagonal holes (covers hop=1 vs hop=2
        // diagonal corner asymmetry and multi-rise slope rings).
        let mut cells = Vec::new();
        for x in 0..16 {
            for y in 0..14 {
                if (x == 4 && y == 5) || (x == 5 && y == 4) || (x == 9 && y == 7) {
                    continue;
                }
                let z = if x < 6 {
                    0
                } else if x < 12 {
                    (x - 6) / 2
                } else {
                    3
                };
                cells.push(SurfaceCell::new(x, y, z));
                if y < 6 {
                    cells.push(SurfaceCell::new(x, y, z + 6));
                }
            }
        }
        cells.sort_unstable();
        cells.dedup();
        let columns = ColumnGrid::from_sorted_indexed(&cells);

        for config in [
            GraphConfig::default(),
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 3,
                max_slope: 0.57735,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 3,
                max_link_cells: 4,
                max_slope: 0.45,
                max_step_cells: 3,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        ] {
            let expected = reference_build_adjacency(&cells, &columns, config);
            let csr = build_adjacency_with_columns(&cells, &columns, config);
            let spec = AdjacencySpec::new(config);
            let mut scratch = Vec::new();
            assert_eq!(csr.len(), expected.len());
            for (i, &cell) in cells.iter().enumerate() {
                let (tgs, cs) = csr.neighbors_slices(i);
                let got_bits: Vec<(u32, u32)> = tgs
                    .iter()
                    .zip(cs)
                    .map(|(&nb, &c)| (nb, c.to_bits()))
                    .collect();
                let exp_bits: Vec<(u32, u32)> = expected[i]
                    .iter()
                    .map(|&(nb, c)| (nb, c.to_bits()))
                    .collect();
                assert_eq!(got_bits, exp_bits, "CSR mismatch at cell {cell:?} cfg={config:?}");

                spec.neighbors_for_cell(cell, &columns, &mut scratch);
                let fly_bits: Vec<(u32, u32)> =
                    scratch.iter().map(|&(nb, c)| (nb, c.to_bits())).collect();
                assert_eq!(fly_bits, exp_bits, "on-the-fly mismatch at cell {cell:?}");

                for &(nb, _) in &expected[i] {
                    assert!(csr.has_edge(i, nb));
                    assert!(spec.are_adjacent(cell, cells[nb as usize], &columns));
                }
                // Spot-check non-neighbors are rejected by are_adjacent too.
                for j in (0..cells.len()).step_by(29) {
                    let is_nb = expected[i].iter().any(|&(nb, _)| nb as usize == j);
                    assert_eq!(
                        spec.are_adjacent(cell, cells[j], &columns),
                        is_nb,
                        "are_adjacent mismatch {cell:?} -> {:?}",
                        cells[j]
                    );
                }
            }
        }
    }

    // Flat fast-path and sparse stepped floor match reference bit-for-bit.
    #[test]
    fn flat_and_sparse_step_match_reference() {
        for has_step in [false, true] {
            let mut cells = Vec::new();
            for x in 0..20 {
                for y in 0..20 {
                    let z = if has_step && x == 10 && y < 3 { 1 } else { 0 };
                    cells.push(SurfaceCell::new(x, y, z));
                }
            }
            cells.sort_unstable();
            let columns = ColumnGrid::from_sorted_indexed(&cells);
            let expected = reference_build_adjacency(&cells, &columns, GraphConfig::default());
            let csr = build_adjacency_with_columns(&cells, &columns, GraphConfig::default());
            for (i, exp) in expected.iter().enumerate() {
                let (tgs, cs) = csr.neighbors_slices(i);
                let got_bits: Vec<(u32, u32)> = tgs
                    .iter()
                    .zip(cs)
                    .map(|(&nb, &c)| (nb, c.to_bits()))
                    .collect();
                let exp_bits: Vec<(u32, u32)> =
                    exp.iter().map(|&(nb, c)| (nb, c.to_bits())).collect();
                assert_eq!(got_bits, exp_bits, "has_step={has_step} idx={i}");
            }
        }
    }

    // 1-cell metric stair step straddling dz=2 (0.095 m -> 0.295 m, true rise 0.20 m) passes
    // under 0 < max_slope < 2.0 while a 0.40 m curb across dz=2 remains rejected.
    #[test]
    fn metric_two_voxel_step() {
        let cells = vec![
            SurfaceCell::new(0, 0, -1),
            SurfaceCell::new(1, 0, 1),
            SurfaceCell::new(2, 0, 3),
        ];
        let surface_z = [0.095_f32, 0.295, 0.700];
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let config = GraphConfig {
            max_link_cells: 2,
            max_step_cells: 2,
            max_slope: 0.80,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        };
        let metric = MetricStep::new(&surface_z, 0.28, 0.20);
        let csr = build_adjacency_with_columns_metric(&cells, &columns, config, metric);
        assert!(csr.has_edge(0, 1), "0.20 m straddling dz=2 step must connect");
        assert!(!csr.has_edge(1, 2), "0.405 m curb across dz=2 must remain blocked");
    }

    // `MetricStep::from_flag` (used on `.nav/` cache reload) must preserve actual map
    // resolution instead of hardcoding 0.20 m.
    #[test]
    fn metric_from_flag_keeps_resolution() {
        let cells = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 1, 1),
            SurfaceCell::new(1, 0, 1),
            SurfaceCell::new(1, 1, 2),
        ];
        let surface_z = [0.00_f32, 0.14, 0.14, 0.27];
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let config = GraphConfig {
            max_link_cells: 2,
            max_step_cells: 2,
            max_slope: 0.80,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        };
        // At 0.10 m resolution, diag 1-cell run = max(0.1414, 0.28) = 0.28 -> max dz = 0.244 < 0.27.
        let m10 = MetricStep::from_flag(&surface_z, 0.28, false, 0.10);
        assert_eq!(m10.unwrap().resolution, 0.10);
        let csr10 = build_adjacency_with_columns_metric(&cells, &columns, config, m10);
        assert!(
            !csr10.has_edge(0, 3),
            "0.27 m rise over 0.14 m diag (0.10 m map) must be rejected by max_slope=0.80"
        );
        // At 0.25 m resolution, diag 1-cell run = 0.3536 -> max dz = 0.303 >= 0.27.
        let m25 = MetricStep::from_flag(&surface_z, 0.28, false, 0.25);
        assert_eq!(m25.unwrap().resolution, 0.25);
        let csr25 = build_adjacency_with_columns_metric(&cells, &columns, config, m25);
        assert!(
            csr25.has_edge(0, 3),
            "0.27 m rise over 0.35 m diag (0.25 m map) must pass max_slope=0.80"
        );
    }

    // A 2-cell hop cannot jump over an intermediate 0.38 m sheer curb when metric_step_limit=0.28 m.
    #[test]
    fn stencil_metric_blocks_tall_curb() {
        let cells = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1, 0, 1),
            SurfaceCell::new(2, 0, 1),
        ];
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let config = GraphConfig {
            max_link_cells: 2,
            max_step_cells: 2,
            max_slope: 0.60,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        };
        let spec = AdjacencySpec::new(config);

        let curb_z = [0.00_f32, 0.38, 0.25];
        let curb_metric = MetricStep::new(&curb_z, 0.28, 0.20);
        let csr_curb = build_adjacency_with_columns_metric(&cells, &columns, config, curb_metric);
        assert!(
            !csr_curb.has_edge(0, 2) && !csr_curb.has_edge(2, 0),
            "2-cell hop must not jump over intermediate 0.38 m sheer curb"
        );
        assert!(!spec.are_adjacent_metric(0, 2, cells[0], cells[2], &columns, curb_metric));
        assert!(!spec.are_adjacent_metric(2, 0, cells[2], cells[0], &columns, curb_metric));

        let ramp_z = [0.00_f32, 0.21, 0.25];
        let ramp_metric = MetricStep::new(&ramp_z, 0.28, 0.20);
        let csr_ramp = build_adjacency_with_columns_metric(&cells, &columns, config, ramp_metric);
        assert!(
            csr_ramp.has_edge(0, 2) && csr_ramp.has_edge(2, 0),
            "2-cell hop over 0.21 m intermediate tread within 0.28 m limit must stay connected"
        );
    }
}

#[cfg(test)]
pub(crate) use tests::{build_adjacency, build_adjacency_with_columns};
