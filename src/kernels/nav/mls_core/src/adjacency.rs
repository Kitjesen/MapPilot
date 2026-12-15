use crate::fast_grid::{fast_map_with_capacity, ColumnGrid, DenseCols};
use crate::{GraphConfig, SurfaceCell};

const PARALLEL_THRESHOLD_CELLS: usize = 4096;
const MAX_THREADS: usize = 8;
const FLAT_TILE_SHIFT: i32 = 3;
const MAX_FLAT_TILES: usize = 16_384;
const MAX_XMAJ_SINGLE_Z_CELLS: usize = 4_000_000;
const XMAJ_MIN_CELLS: usize = 131_072;

/// Temporary X-major single-level column cache aligned with `(x, y, z)` cell scan order.
/// Encodes each column's level in one `i32` (`i32::MIN` = empty, `z` = single-level,
/// `i32::MAX` = multi-level fallback to `DenseCols`), cutting random 3-array DRAM misses
/// during 48-column rise scans and stencil checks on 3D multi-floor/sloped maps.
struct XmajCache<'a> {
    dense: DenseCols<'a>,
    single_z: Vec<i32>,
    single_idx: Vec<u32>,
}

impl<'a> XmajCache<'a> {
    fn try_build(dense: DenseCols<'a>) -> Option<Self> {
        let total = dense.width.checked_mul(dense.height)?;
        if total == 0 || total > MAX_XMAJ_SINGLE_Z_CELLS {
            return None;
        }
        let w = dense.width;
        let h = dense.height;
        let mut single_z = vec![i32::MIN; total];
        let mut single_idx = vec![0u32; total];
        for y in 0..h {
            let y_row = y * w;
            for x in 0..w {
                let dslot = y_row + x;
                let len = dense.lens[dslot];
                if len == 0 {
                    continue;
                }
                let xslot = x * h + y;
                if len == 1 {
                    let (tz, idx) = dense.values[dense.starts[dslot] as usize];
                    single_z[xslot] = tz;
                    single_idx[xslot] = idx;
                } else {
                    single_z[xslot] = i32::MAX;
                }
            }
        }
        Some(Self {
            dense,
            single_z,
            single_idx,
        })
    }

    #[inline(always)]
    fn find_z(&self, x: i32, y: i32, z: i32) -> Option<u32> {
        let dx = x.wrapping_sub(self.dense.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.dense.min_y) as u32 as usize;
        if dx >= self.dense.width || dy >= self.dense.height {
            return None;
        }
        let xslot = dx * self.dense.height + dy;
        let sz = self.single_z[xslot];
        if sz == z {
            return Some(self.single_idx[xslot]);
        }
        if sz != i32::MAX {
            return None;
        }
        self.dense.find_z_slot(dy * self.dense.width + dx, z)
    }

    #[inline(always)]
    fn has_level(&self, x: i32, y: i32, z_lo: i32, z_hi: i32) -> bool {
        let dx = x.wrapping_sub(self.dense.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.dense.min_y) as u32 as usize;
        if dx >= self.dense.width || dy >= self.dense.height {
            return false;
        }
        let xslot = dx * self.dense.height + dy;
        let sz = self.single_z[xslot];
        if sz == i32::MIN {
            return false;
        }
        if sz != i32::MAX {
            return sz >= z_lo && sz <= z_hi;
        }
        let dslot = dy * self.dense.width + dx;
        let start = self.dense.starts[dslot] as usize;
        let len = self.dense.lens[dslot] as usize;
        let levels = &self.dense.values[start..start + len];
        if len <= 8 {
            levels.iter().any(|&(tz, _)| tz >= z_lo && tz <= z_hi)
        } else {
            let pos = levels.partition_point(|&(tz, _)| tz < z_lo);
            pos < len && levels[pos].0 <= z_hi
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct MetricStep<'a> {
    pub(crate) surface_z: &'a [f32],
    pub(crate) limit: f32,
    pub(crate) check_flat: bool,
}

impl<'a> MetricStep<'a> {
    #[inline]
    pub(crate) fn new(surface_z: &'a [f32], limit: f32, resolution: f64) -> Option<Self> {
        if limit <= 0.0 || surface_z.is_empty() {
            return None;
        }
        let check_flat = resolution.is_finite() && resolution > f64::from(limit) - 1e-6;
        Some(Self {
            surface_z,
            limit,
            check_flat,
        })
    }

    #[inline(always)]
    pub(crate) fn from_flag(surface_z: &'a [f32], limit: f32, check_flat: bool) -> Option<Self> {
        if limit <= 0.0 || surface_z.is_empty() {
            return None;
        }
        Some(Self {
            surface_z,
            limit,
            check_flat,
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

#[inline]
fn eval_stencil_xmaj(cell: SurfaceCell, steps: &[StencilStep], xmaj: &XmajCache<'_>) -> bool {
    for &s in steps {
        let band_lo = cell.z + s.dlo;
        let band_hi = cell.z + s.dhi;
        if s.ox != i32::MIN && !xmaj.has_level(cell.x + s.ox, cell.y + s.oy, band_lo, band_hi) {
            return false;
        }
        match s.diag_mode {
            1 => {
                if !(xmaj.has_level(cell.x + s.diag_ax, cell.y + s.diag_ay, band_lo, band_hi)
                    || xmaj.has_level(cell.x + s.diag_bx, cell.y + s.diag_by, band_lo, band_hi))
                {
                    return false;
                }
            }
            2 => {
                if !(xmaj.has_level(cell.x + s.diag_ax, cell.y + s.diag_ay, band_lo, band_hi)
                    && xmaj.has_level(cell.x + s.diag_bx, cell.y + s.diag_by, band_lo, band_hi))
                {
                    return false;
                }
            }
            _ => {}
        }
    }
    true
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

    #[cfg(test)]
    #[inline]
    pub(crate) fn len(&self) -> usize {
        self.offsets.len().saturating_sub(1)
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

    #[inline]
    pub(crate) fn has_edge(&self, from: usize, to: u32) -> bool {
        let links = self.neighbors(from);
        if links.len() <= 16 {
            links.iter().any(|&(nb, _)| nb == to)
        } else {
            links.binary_search_by_key(&to, |&(nb, _)| nb).is_ok()
        }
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
    pos_start: u32,
    pos_len: u16,
    neg_start: u32,
    neg_len: u16,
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
    max_rise_dx: i32,
    max_rise_dy: i32,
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
fn eval_stencil(
    cell: SurfaceCell,
    steps: &[StencilStep],
    columns: &ColumnGrid<(i32, u32)>,
) -> bool {
    for &s in steps {
        let band_lo = cell.z + s.dlo;
        let band_hi = cell.z + s.dhi;
        if s.ox != i32::MIN && !has_level(columns, cell.x + s.ox, cell.y + s.oy, band_lo, band_hi) {
            return false;
        }
        match s.diag_mode {
            1 => {
                if !(has_level(
                    columns,
                    cell.x + s.diag_ax,
                    cell.y + s.diag_ay,
                    band_lo,
                    band_hi,
                ) || has_level(
                    columns,
                    cell.x + s.diag_bx,
                    cell.y + s.diag_by,
                    band_lo,
                    band_hi,
                )) {
                    return false;
                }
            }
            2 => {
                if !(has_level(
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
        let mut max_rise_dx = 0i32;
        let mut max_rise_dy = 0i32;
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
                    if config.max_slope > 0.0 && rise as f32 > config.max_slope * run + 1e-6 {
                        continue;
                    }
                    if run > max_run + 1e-6 {
                        continue;
                    }
                    let (pos_start, pos_len) =
                        compile_stencil(dx, dy, rise, config.max_slope, &mut stencils);
                    let (neg_start, neg_len) =
                        compile_stencil(dx, dy, -rise, config.max_slope, &mut stencils);
                    let entry = RiseEntry {
                        rise,
                        cost: run.hypot(rise as f32),
                        pos_start,
                        pos_len,
                        neg_start,
                        neg_len,
                    };
                    max_rise_dx = max_rise_dx.max(dx.abs());
                    max_rise_dy = max_rise_dy.max(dy.abs());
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
            max_rise_dx,
            max_rise_dy,
            diag_cost: 1.0_f32.hypot(1.0),
            rise_columns,
            rise_entries,
            stencils,
        }
    }

    #[inline]
    pub(crate) fn max_rise_reach(&self) -> i32 {
        self.max_rise_dx.max(self.max_rise_dy).max(1)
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

    #[inline]
    fn push_flat_neighbors_dense(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        d: &DenseCols<'_>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let cx = cell.x.wrapping_sub(d.min_x) as u32 as usize;
        let cy = cell.y.wrapping_sub(d.min_y) as u32 as usize;
        let z = cell.z;
        let diag = self.diag_cost;
        let flat = metric.filter(|m| m.check_flat);
        let filter_nb =
            |nb: Option<u32>| nb.filter(|&o| flat.is_none_or(|m| m.ok(cell_idx, o)));
        if cx >= 1 && cx + 1 < d.width && cy >= 1 && cy + 1 < d.height {
            let w = d.width;
            let slot = cy * w + cx;
            let xm = filter_nb(d.find_z_slot(slot - 1, z));
            let xp = filter_nb(d.find_z_slot(slot + 1, z));
            let ym = filter_nb(d.find_z_slot(slot - w, z));
            let yp = filter_nb(d.find_z_slot(slot + w, z));
            if let (Some(c1), Some(c2)) = (xm, ym) {
                if let Some(o) = d.find_z_slot(slot - w - 1, z) {
                    if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                        out.push((o, diag));
                    }
                }
            }
            if let Some(o) = xm {
                out.push((o, 1.0));
            }
            if let (Some(c1), Some(c2)) = (xm, yp) {
                if let Some(o) = d.find_z_slot(slot + w - 1, z) {
                    if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                        out.push((o, diag));
                    }
                }
            }
            if let Some(o) = ym {
                out.push((o, 1.0));
            }
            if let Some(o) = yp {
                out.push((o, 1.0));
            }
            if let (Some(c1), Some(c2)) = (xp, ym) {
                if let Some(o) = d.find_z_slot(slot - w + 1, z) {
                    if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                        out.push((o, diag));
                    }
                }
            }
            if let Some(o) = xp {
                out.push((o, 1.0));
            }
            if let (Some(c1), Some(c2)) = (xp, yp) {
                if let Some(o) = d.find_z_slot(slot + w + 1, z) {
                    if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                        out.push((o, diag));
                    }
                }
            }
            return;
        }
        let (x, y) = (cell.x, cell.y);
        let xm = filter_nb(d.find_z(x - 1, y, z));
        let xp = filter_nb(d.find_z(x + 1, y, z));
        let ym = filter_nb(d.find_z(x, y - 1, z));
        let yp = filter_nb(d.find_z(x, y + 1, z));
        if let (Some(c1), Some(c2)) = (xm, ym) {
            if let Some(o) = d.find_z(x - 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xm {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xm, yp) {
            if let Some(o) = d.find_z(x - 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = ym {
            out.push((o, 1.0));
        }
        if let Some(o) = yp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, ym) {
            if let Some(o) = d.find_z(x + 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, yp) {
            if let Some(o) = d.find_z(x + 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn push_rise_for_col_dense(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        col: RiseColumn,
        d: &DenseCols<'_>,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        let nx = (cell.x + col.dx).wrapping_sub(d.min_x) as u32 as usize;
        let ny = (cell.y + col.dy).wrapping_sub(d.min_y) as u32 as usize;
        if nx >= d.width || ny >= d.height {
            return;
        }
        let nslot = ny * d.width + nx;
        let len = d.lens[nslot] as usize;
        if len == 0 {
            return;
        }
        let start = d.starts[nslot] as usize;
        if len == 1 {
            let (tz, other) = d.values[start];
            let dz = tz - cell.z;
            if dz == 0 {
                return;
            }
            let rise = dz.abs();
            if rise > self.max_rise || !metric_step_ok(cell_idx, other, metric) {
                return;
            }
            let entries = &self.rise_entries
                [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
            for entry in entries {
                if entry.rise == rise {
                    let (s_start, s_len) = if dz > 0 {
                        (entry.pos_start, entry.pos_len)
                    } else {
                        (entry.neg_start, entry.neg_len)
                    };
                    if eval_stencil(cell, self.stencil_slice(s_start, s_len), columns) {
                        out.push((other, entry.cost));
                    }
                    break;
                }
            }
            return;
        }
        let entries = &self.rise_entries
            [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
        for &(tz, other) in &d.values[start..start + len] {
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
                    let (s_start, s_len) = if dz > 0 {
                        (entry.pos_start, entry.pos_len)
                    } else {
                        (entry.neg_start, entry.neg_len)
                    };
                    if eval_stencil(cell, self.stencil_slice(s_start, s_len), columns) {
                        out.push((other, entry.cost));
                    }
                    break;
                }
            }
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
        if let (Some(c1), Some(c2)) = (xm, ym) {
            if let Some(o) = Self::find_z(columns, x - 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xm {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xm, yp) {
            if let Some(o) = Self::find_z(columns, x - 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = ym {
            out.push((o, 1.0));
        }
        if let Some(o) = yp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, ym) {
            if let Some(o) = Self::find_z(columns, x + 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, yp) {
            if let Some(o) = Self::find_z(columns, x + 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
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
                    let (s_start, s_len) = if dz > 0 {
                        (entry.pos_start, entry.pos_len)
                    } else {
                        (entry.neg_start, entry.neg_len)
                    };
                    if eval_stencil(cell, self.stencil_slice(s_start, s_len), columns) {
                        out.push((other, entry.cost));
                    }
                    break;
                }
            }
        }
    }

    /// Flat-only neighbor lookup for cells proven to have no `dz != 0` cell within
    /// `±(max_rise_dx, max_rise_dy)`. Produces bit-exact output to `neighbors_for_cell`.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn neighbors_for_cell_flat(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        dense: Option<&DenseCols<'_>>,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        if let Some(d) = dense {
            self.push_flat_neighbors_dense(cell_idx, cell, d, metric, out);
        } else {
            self.push_flat_neighbors(cell_idx, cell, columns, metric, out);
        }
        if !sorted_cells {
            out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
        }
    }

    /// Dominant-Z filtered lookup for a cell at `z == z_dom` that lies near at least
    /// one non-dominant-Z column: filters `rise_columns` via a 1-byte L1 mask before
    /// touching `ColumnGrid`.
    #[allow(clippy::too_many_arguments)]
    fn neighbors_for_cell_dom_z(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        dense: Option<&DenseCols<'_>>,
        dom: &DomZMask,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        if let Some(d) = dense {
            self.push_flat_neighbors_dense(cell_idx, cell, d, metric, out);
        } else {
            self.push_flat_neighbors(cell_idx, cell, columns, metric, out);
        }
        let flat_len = out.len();
        for &col in &self.rise_columns {
            let nx = (cell.x + col.dx).wrapping_sub(dom.min_x) as u32 as usize;
            let ny = (cell.y + col.dy).wrapping_sub(dom.min_y) as u32 as usize;
            if nx >= dom.width || ny >= dom.height || dom.col_has_non_dom[ny * dom.width + nx] == 0
            {
                continue;
            }
            if let Some(d) = dense {
                self.push_rise_for_col_dense(cell_idx, cell, col, d, columns, metric, out);
            } else {
                self.push_rise_for_col(cell_idx, cell, col, columns, metric, out);
            }
        }
        if !sorted_cells || out.len() > flat_len {
            out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
        }
    }

    fn neighbors_for_cell_xmaj(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        xmaj: &XmajCache<'_>,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        let (x, y, z) = (cell.x, cell.y, cell.z);
        let diag = self.diag_cost;
        let flat = metric.filter(|m| m.check_flat);
        let filter_nb =
            |nb: Option<u32>| nb.filter(|&o| flat.is_none_or(|m| m.ok(cell_idx, o)));
        let xm = filter_nb(xmaj.find_z(x - 1, y, z));
        let xp = filter_nb(xmaj.find_z(x + 1, y, z));
        let ym = filter_nb(xmaj.find_z(x, y - 1, z));
        let yp = filter_nb(xmaj.find_z(x, y + 1, z));
        if let (Some(c1), Some(c2)) = (xm, ym) {
            if let Some(o) = xmaj.find_z(x - 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xm {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xm, yp) {
            if let Some(o) = xmaj.find_z(x - 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = ym {
            out.push((o, 1.0));
        }
        if let Some(o) = yp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, ym) {
            if let Some(o) = xmaj.find_z(x + 1, y - 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        if let Some(o) = xp {
            out.push((o, 1.0));
        }
        if let (Some(c1), Some(c2)) = (xp, yp) {
            if let Some(o) = xmaj.find_z(x + 1, y + 1, z) {
                if diag_flat_ok(cell_idx, o, c1, c2, flat) {
                    out.push((o, diag));
                }
            }
        }
        let flat_len = out.len();
        let d = &xmaj.dense;
        let w = d.width;
        let h = d.height;
        let max_rise = self.max_rise;
        for &col in &self.rise_columns {
            let nx = (x + col.dx).wrapping_sub(d.min_x) as u32 as usize;
            let ny = (y + col.dy).wrapping_sub(d.min_y) as u32 as usize;
            if nx >= w || ny >= h {
                continue;
            }
            let xslot = nx * h + ny;
            let sz = xmaj.single_z[xslot];
            if sz == i32::MIN || sz == z {
                continue;
            }
            let entries = &self.rise_entries
                [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
            if sz != i32::MAX {
                let dz = sz - z;
                let rise = dz.abs();
                let other = xmaj.single_idx[xslot];
                if rise > max_rise || !metric_step_ok(cell_idx, other, metric) {
                    continue;
                }
                for entry in entries {
                    if entry.rise == rise {
                        let (s_start, s_len) = if dz > 0 {
                            (entry.pos_start, entry.pos_len)
                        } else {
                            (entry.neg_start, entry.neg_len)
                        };
                        if eval_stencil_xmaj(cell, self.stencil_slice(s_start, s_len), xmaj) {
                            out.push((other, entry.cost));
                        }
                        break;
                    }
                }
            } else {
                let dslot = ny * w + nx;
                let start = d.starts[dslot] as usize;
                let len = d.lens[dslot] as usize;
                for &(tz, other) in &d.values[start..start + len] {
                    let dz = tz - z;
                    if dz == 0 {
                        continue;
                    }
                    let rise = dz.abs();
                    if rise > max_rise || !metric_step_ok(cell_idx, other, metric) {
                        continue;
                    }
                    for entry in entries {
                        if entry.rise == rise {
                            let (s_start, s_len) = if dz > 0 {
                                (entry.pos_start, entry.pos_len)
                            } else {
                                (entry.neg_start, entry.neg_len)
                            };
                            if eval_stencil_xmaj(cell, self.stencil_slice(s_start, s_len), xmaj) {
                                out.push((other, entry.cost));
                            }
                            break;
                        }
                    }
                }
            }
        }
        if !sorted_cells || out.len() > flat_len {
            out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn neighbors_for_cell_fast(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        dense: Option<&DenseCols<'_>>,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        if let Some(d) = dense {
            self.push_flat_neighbors_dense(cell_idx, cell, d, metric, out);
            let flat_len = out.len();
            for &col in &self.rise_columns {
                self.push_rise_for_col_dense(cell_idx, cell, col, d, columns, metric, out);
            }
            if !sorted_cells || out.len() > flat_len {
                out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
            }
        } else {
            self.push_flat_neighbors(cell_idx, cell, columns, metric, out);
            let flat_len = out.len();
            for &col in &self.rise_columns {
                self.push_rise_for_col(cell_idx, cell, col, columns, metric, out);
            }
            if !sorted_cells || out.len() > flat_len {
                out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
            }
        }
    }

    /// Compute the exact sorted neighbor list for one surface cell on-the-fly.
    #[cfg(test)]
    pub(crate) fn neighbors_for_cell(
        &self,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        out: &mut Vec<(u32, f32)>,
    ) {
        self.neighbors_for_cell_metric(0, cell, columns, None, out);
    }

    pub(crate) fn neighbors_for_cell_metric(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        self.push_flat_neighbors(cell_idx, cell, columns, metric, out);
        for &col in &self.rise_columns {
            self.push_rise_for_col(cell_idx, cell, col, columns, metric, out);
        }
        out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
    }

    /// Exact O(1) adjacency predicate between two existing surface cells without
    /// materializing the full-map CSR table.
    #[cfg(test)]
    pub(crate) fn are_adjacent(
        &self,
        a: SurfaceCell,
        b: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
    ) -> bool {
        self.are_adjacent_metric(0, 0, a, b, columns, None)
    }

    pub(crate) fn are_adjacent_metric(
        &self,
        a_idx: usize,
        b_idx: usize,
        a: SurfaceCell,
        b: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        metric: Option<MetricStep<'_>>,
    ) -> bool {
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let dz = b.z - a.z;
        if dx == 0 && dy == 0 {
            return false;
        }
        if dz == 0 {
            let adx = dx.abs();
            let ady = dy.abs();
            if adx > 1 || ady > 1 {
                return false;
            }
            let flat = metric.filter(|m| m.check_flat);
            if let Some(m) = flat {
                if !m.ok(a_idx, b_idx as u32) {
                    return false;
                }
            }
            if adx == 0 || ady == 0 {
                return true;
            }
            if let Some(m) = flat {
                let Some(c1) = Self::find_z(columns, a.x + dx, a.y, a.z) else {
                    return false;
                };
                let Some(c2) = Self::find_z(columns, a.x, a.y + dy, a.z) else {
                    return false;
                };
                return m.ok(a_idx, c1)
                    && m.ok(a_idx, c2)
                    && m.ok(b_idx, c1)
                    && m.ok(b_idx, c2);
            }
            return has_level(columns, a.x + dx, a.y, a.z, a.z)
                && has_level(columns, a.x, a.y + dy, a.z, a.z);
        }
        let rise = dz.abs();
        if rise > self.max_rise || !metric_step_ok(a_idx, b_idx as u32, metric) {
            return false;
        }
        let Ok(col_idx) = self
            .rise_columns
            .binary_search_by_key(&(dy, dx), |c| (c.dy, c.dx))
        else {
            return false;
        };
        let col = self.rise_columns[col_idx];
        let entries = &self.rise_entries
            [col.entry_start as usize..(col.entry_start as usize + col.entry_len as usize)];
        let Some(off) = entries.iter().find(|e| e.rise == rise) else {
            return false;
        };
        if dz > 0 {
            eval_stencil(a, self.stencil_slice(off.pos_start, off.pos_len), columns)
        } else {
            eval_stencil(a, self.stencil_slice(off.neg_start, off.neg_len), columns)
        }
    }
}

#[cfg(test)]
pub(crate) fn build_adjacency(cells: &[SurfaceCell], config: GraphConfig) -> CsrAdjacency {
    let columns = ColumnGrid::from_sorted_indexed(cells);
    build_adjacency_with_columns(cells, &columns, config)
}

#[cfg(test)]
pub(crate) fn build_adjacency_with_columns(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    config: GraphConfig,
) -> CsrAdjacency {
    build_adjacency_with_columns_metric(cells, columns, config, None)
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

const MAX_DOM_Z_GRID_CELLS: usize = 1_000_000;

struct DomZMask {
    z_dom: i32,
    min_x: i32,
    min_y: i32,
    width: usize,
    height: usize,
    col_has_non_dom: Vec<u8>,
    near_non_dom: Vec<u8>,
}

enum FlatTileMask {
    AllFlat,
    DominantZ(DomZMask),
    PerTile {
        tx0: i32,
        ty0: i32,
        tw: usize,
        flat: Vec<bool>,
    },
    None,
}

impl FlatTileMask {
    fn build(
        cells: &[SurfaceCell],
        columns: &ColumnGrid<(i32, u32)>,
        spec: &AdjacencySpec,
    ) -> (Self, bool) {
        if cells.is_empty() {
            return (Self::AllFlat, true);
        }
        // Boyer-Moore majority vote finds the true dominant floor elevation even when
        // an obstacle sits at the middle index of a local update window.
        let mut z_dom = 0i32;
        let mut vote = 0i32;
        let mut has_live = false;
        for &c in cells {
            if c.x == i32::MIN {
                continue;
            }
            has_live = true;
            if vote == 0 {
                z_dom = c.z;
                vote = 1;
            } else if c.z == z_dom {
                vote += 1;
            } else {
                vote -= 1;
            }
        }
        if !has_live {
            return (Self::AllFlat, false);
        }
        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        let mut min_z = i32::MAX;
        let mut max_z = i32::MIN;
        let mut non_dom_count = 0usize;
        let mut strictly_sorted = true;
        let mut prev: Option<SurfaceCell> = None;
        for &c in cells {
            if c.x == i32::MIN {
                strictly_sorted = false;
                continue;
            }
            if let Some(p) = prev {
                if p >= c {
                    strictly_sorted = false;
                }
            }
            prev = Some(c);
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
            min_z = min_z.min(c.z);
            max_z = max_z.max(c.z);
            if c.z != z_dom {
                non_dom_count += 1;
            }
        }
        if spec.rise_columns.is_empty() || min_z == max_z {
            return (Self::AllFlat, strictly_sorted);
        }
        if non_dom_count.saturating_mul(2) <= cells.len() {
            if let Some((gx0, gx1, gy0, gy1)) = columns.dense_bounds() {
                if gx0 <= gx1 && gy0 <= gy1 {
                    let width = (i64::from(gx1) - i64::from(gx0) + 1) as usize;
                    let height = (i64::from(gy1) - i64::from(gy0) + 1) as usize;
                    let grid_len = width.saturating_mul(height);
                    if grid_len > 0 && grid_len <= MAX_DOM_Z_GRID_CELLS {
                        let mut col_has_non_dom = vec![0u8; grid_len];
                        let mut near_non_dom = vec![0u8; grid_len];
                        let rx = spec.max_rise_dx.max(0) as usize;
                        let ry = spec.max_rise_dy.max(0) as usize;
                        for &c in cells {
                            if c.x == i32::MIN
                                || c.z == z_dom
                                || (c.z - z_dom).abs() > spec.max_rise
                            {
                                continue;
                            }
                            let cx = (c.x - gx0) as usize;
                            let cy = (c.y - gy0) as usize;
                            let slot = cy * width + cx;
                            if col_has_non_dom[slot] == 0 {
                                col_has_non_dom[slot] = 1;
                                let x0 = cx.saturating_sub(rx);
                                let x1 = (cx + rx).min(width - 1);
                                let y0 = cy.saturating_sub(ry);
                                let y1 = (cy + ry).min(height - 1);
                                for ny in y0..=y1 {
                                    let row = ny * width;
                                    near_non_dom[row + x0..=row + x1].fill(1);
                                }
                            }
                        }
                        return (
                            Self::DominantZ(DomZMask {
                                z_dom,
                                min_x: gx0,
                                min_y: gy0,
                                width,
                                height,
                                col_has_non_dom,
                                near_non_dom,
                            }),
                            strictly_sorted,
                        );
                    }
                }
            }
        }
        let tx0 = min_x >> FLAT_TILE_SHIFT;
        let tx1 = max_x >> FLAT_TILE_SHIFT;
        let ty0 = min_y >> FLAT_TILE_SHIFT;
        let ty1 = max_y >> FLAT_TILE_SHIFT;
        let tile_side = 1i32 << FLAT_TILE_SHIFT;
        let pad_tx = ((spec.max_rise_dx + tile_side - 1) >> FLAT_TILE_SHIFT) as isize;
        let pad_ty = ((spec.max_rise_dy + tile_side - 1) >> FLAT_TILE_SHIFT) as isize;
        let tw = (i64::from(tx1) - i64::from(tx0) + 1) as usize;
        let th = (i64::from(ty1) - i64::from(ty0) + 1) as usize;
        let tile_count = tw.saturating_mul(th);
        if tile_count > MAX_FLAT_TILES || tile_count > cells.len() || pad_tx > 2 || pad_ty > 2 {
            return (Self::None, strictly_sorted);
        }
        let mut tile_z = vec![(i32::MAX, i32::MIN); tile_count];
        for &c in cells {
            if c.x == i32::MIN {
                continue;
            }
            let slot = ((c.y >> FLAT_TILE_SHIFT) - ty0) as usize * tw
                + ((c.x >> FLAT_TILE_SHIFT) - tx0) as usize;
            let entry = &mut tile_z[slot];
            if c.z < entry.0 {
                entry.0 = c.z;
            }
            if c.z > entry.1 {
                entry.1 = c.z;
            }
        }
        let mut flat = vec![false; tile_count];
        for ty in 0..th {
            let ny0 = (ty as isize - pad_ty).max(0) as usize;
            let ny1 = (ty as isize + pad_ty).min(th as isize - 1) as usize;
            for tx in 0..tw {
                let (z0, z1) = tile_z[ty * tw + tx];
                if z0 != z1 {
                    continue;
                }
                let nx0 = (tx as isize - pad_tx).max(0) as usize;
                let nx1 = (tx as isize + pad_tx).min(tw as isize - 1) as usize;
                let mut uniform = true;
                'halo: for ny in ny0..=ny1 {
                    let row = ny * tw;
                    for nx in nx0..=nx1 {
                        let (nz0, nz1) = tile_z[row + nx];
                        if nz0 <= nz1
                            && !(nz0 == z0 && nz1 == z0)
                            && nz0 <= z0.saturating_add(spec.max_rise)
                            && nz1 >= z0.saturating_sub(spec.max_rise)
                        {
                            uniform = false;
                            break 'halo;
                        }
                    }
                }
                flat[ty * tw + tx] = uniform;
            }
        }
        (Self::PerTile { tx0, ty0, tw, flat }, strictly_sorted)
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn fill_neighbors(
        &self,
        cell_idx: usize,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        dense: Option<&DenseCols<'_>>,
        xmaj: Option<&XmajCache<'_>>,
        spec: &AdjacencySpec,
        sorted_cells: bool,
        metric: Option<MetricStep<'_>>,
        out: &mut Vec<(u32, f32)>,
    ) {
        match self {
            Self::AllFlat => spec.neighbors_for_cell_flat(
                cell_idx,
                cell,
                columns,
                dense,
                sorted_cells,
                metric,
                out,
            ),
            Self::DominantZ(dom) => {
                if cell.z == dom.z_dom {
                    let slot =
                        (cell.y - dom.min_y) as usize * dom.width + (cell.x - dom.min_x) as usize;
                    if dom.near_non_dom[slot] == 0 {
                        spec.neighbors_for_cell_flat(
                            cell_idx,
                            cell,
                            columns,
                            dense,
                            sorted_cells,
                            metric,
                            out,
                        );
                    } else {
                        spec.neighbors_for_cell_dom_z(
                            cell_idx,
                            cell,
                            columns,
                            dense,
                            dom,
                            sorted_cells,
                            metric,
                            out,
                        );
                    }
                } else if let Some(xc) = xmaj {
                    spec.neighbors_for_cell_xmaj(cell_idx, cell, xc, sorted_cells, metric, out);
                } else {
                    spec.neighbors_for_cell_fast(
                        cell_idx,
                        cell,
                        columns,
                        dense,
                        sorted_cells,
                        metric,
                        out,
                    );
                }
            }
            Self::PerTile { tx0, ty0, tw, flat } => {
                let slot = ((cell.y >> FLAT_TILE_SHIFT) - *ty0) as usize * *tw
                    + ((cell.x >> FLAT_TILE_SHIFT) - *tx0) as usize;
                if flat[slot] {
                    spec.neighbors_for_cell_flat(
                        cell_idx,
                        cell,
                        columns,
                        dense,
                        sorted_cells,
                        metric,
                        out,
                    );
                } else if let Some(xc) = xmaj {
                    spec.neighbors_for_cell_xmaj(cell_idx, cell, xc, sorted_cells, metric, out);
                } else {
                    spec.neighbors_for_cell_fast(
                        cell_idx,
                        cell,
                        columns,
                        dense,
                        sorted_cells,
                        metric,
                        out,
                    );
                }
            }
            Self::None => {
                if let Some(xc) = xmaj {
                    spec.neighbors_for_cell_xmaj(cell_idx, cell, xc, sorted_cells, metric, out);
                } else {
                    spec.neighbors_for_cell_fast(
                        cell_idx,
                        cell,
                        columns,
                        dense,
                        sorted_cells,
                        metric,
                        out,
                    );
                }
            }
        }
    }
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
    let (flat_mask, sorted_cells) = FlatTileMask::build(cells, columns, spec);
    let dense = columns.as_dense();
    let xmaj = if n >= XMAJ_MIN_CELLS && !matches!(flat_mask, FlatTileMask::AllFlat) {
        dense.as_ref().and_then(|d| {
            if d.width.saturating_mul(d.height) > n.saturating_mul(6) {
                return None;
            }
            XmajCache::try_build(DenseCols {
                min_x: d.min_x,
                min_y: d.min_y,
                width: d.width,
                height: d.height,
                starts: d.starts,
                lens: d.lens,
                values: d.values,
            })
        })
    } else {
        None
    };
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
            if cell.x == i32::MIN {
                offsets.push(edges.len() as u32);
                continue;
            }
            flat_mask.fill_neighbors(
                cell_idx,
                cell,
                columns,
                dense.as_ref(),
                xmaj.as_ref(),
                spec,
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
    let flat_ref = &flat_mask;
    let dense_ref = dense.as_ref();
    let xmaj_ref = xmaj.as_ref();
    let chunk_results: Vec<AdjChunk> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for (chunk_i, chunk) in cells.chunks(chunk_size).enumerate() {
            let base_idx = chunk_i * chunk_size;
            handles.push(scope.spawn(move || {
                let mut counts = Vec::with_capacity(chunk.len());
                let mut local_edges = Vec::with_capacity(chunk.len().saturating_mul(10));
                let mut scratch = Vec::with_capacity(32);
                for (offset, &cell) in chunk.iter().enumerate() {
                    if cell.x == i32::MIN {
                        counts.push(0u32);
                        continue;
                    }
                    flat_ref.fill_neighbors(
                        base_idx + offset,
                        cell,
                        columns,
                        dense_ref,
                        xmaj_ref,
                        spec,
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

#[cfg(test)]
mod tests {
    use super::*;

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
                let got_bits: Vec<(u32, u32)> = csr
                    .neighbors(i)
                    .iter()
                    .map(|&(nb, c)| (nb, c.to_bits()))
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
}
