use crate::fast_grid::ColumnGrid;
use crate::{GraphConfig, SurfaceCell};

const PARALLEL_THRESHOLD_CELLS: usize = 4096;
const MAX_THREADS: usize = 8;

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

/// Compact CSR adjacency storing `(neighbor_cell_idx, base_cost)` per surface cell.
#[derive(Clone, Debug, Default)]
pub(crate) struct CsrAdjacency {
    offsets: Vec<u32>,
    edges: Vec<(u32, f32)>,
}

impl CsrAdjacency {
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
struct FlatHop {
    dx: i32,
    dy: i32,
    cost: f32,
    stencil_start: u32,
    stencil_len: u16,
    is_cardinal: bool,
}

#[derive(Clone, Copy, Debug)]
struct RiseOffset {
    dx: i32,
    dy: i32,
    cost: f32,
    pos_start: u32,
    pos_len: u16,
    neg_start: u32,
    neg_len: u16,
}

#[derive(Clone, Debug)]
struct RiseRing {
    rise: i32,
    offsets: Vec<RiseOffset>,
}

/// Precompiled offsets and integer continuity stencils shared by eager CSR build
/// and on-the-fly local neighborhood / edge verification queries.
#[derive(Clone, Debug)]
pub(crate) struct AdjacencySpec {
    base_hop: i32,
    max_rise: i32,
    flat_rays: [Vec<FlatHop>; 8],
    rise_rings: Vec<RiseRing>,
    stencils: Vec<StencilStep>,
}

fn compile_stencil(dx: i32, dy: i32, dz: i32, pool: &mut Vec<StencilStep>) -> (u32, u16) {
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
        let dlo = z_lo_rel.max(z_mid_rel - 1);
        let dhi = z_hi_rel.min(z_mid_rel + 1);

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
        let base_hop = config.node_spacing_cells.max(1);
        let max_rise = if config.max_step_cells > 0 {
            vertical.min(config.max_step_cells)
        } else {
            vertical
        };

        let mut stencils = Vec::new();
        let flat_rays: [Vec<FlatHop>; 8] = std::array::from_fn(|dir_idx| {
            let (dir_x, dir_y) = FLAT_DIRS[dir_idx];
            let is_cardinal = dir_x == 0 || dir_y == 0;
            let mut ray = Vec::with_capacity(base_hop as usize);
            for hop in 1..=base_hop {
                let dx = dir_x * hop;
                let dy = dir_y * hop;
                let cost = (dx as f32).hypot(dy as f32);
                let (stencil_start, stencil_len) = compile_stencil(dx, dy, 0, &mut stencils);
                ray.push(FlatHop {
                    dx,
                    dy,
                    cost,
                    stencil_start,
                    stencil_len,
                    is_cardinal,
                });
            }
            ray
        });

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
                    let (pos_start, pos_len) = compile_stencil(dx, dy, rise, &mut stencils);
                    let (neg_start, neg_len) = compile_stencil(dx, dy, -rise, &mut stencils);
                    offsets.push(RiseOffset {
                        dx,
                        dy,
                        cost: run.hypot(rise as f32),
                        pos_start,
                        pos_len,
                        neg_start,
                        neg_len,
                    });
                }
            }
            if !offsets.is_empty() {
                rise_rings.push(RiseRing { rise, offsets });
            }
        }

        Self {
            base_hop,
            max_rise,
            flat_rays,
            rise_rings,
            stencils,
        }
    }

    #[inline]
    fn stencil_slice(&self, start: u32, len: u16) -> &[StencilStep] {
        let s = start as usize;
        &self.stencils[s..s + len as usize]
    }

    /// Compute the exact sorted neighbor list for one surface cell on-the-fly.
    pub(crate) fn neighbors_for_cell(
        &self,
        cell: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
        out: &mut Vec<(u32, f32)>,
    ) {
        out.clear();
        for ray in &self.flat_rays {
            for hop in ray {
                let Some(targets) = columns.get(cell.x + hop.dx, cell.y + hop.dy) else {
                    // For flat hops (`dz == 0`), every intermediate step along the ray is an
                    // exact sample of all longer hops along the same direction.
                    break;
                };
                let found = if targets.len() <= 8 {
                    targets
                        .iter()
                        .find_map(|&(tz, other)| (tz == cell.z).then_some(other))
                } else {
                    targets
                        .binary_search_by_key(&cell.z, |&(tz, _)| tz)
                        .ok()
                        .map(|pos| targets[pos].1)
                };
                let Some(other) = found else {
                    break;
                };
                if hop.is_cardinal
                    || eval_stencil(
                        cell,
                        self.stencil_slice(hop.stencil_start, hop.stencil_len),
                        columns,
                    )
                {
                    out.push((other, hop.cost));
                }
            }
        }
        for ring in &self.rise_rings {
            let rise = ring.rise;
            let z_up = cell.z + rise;
            let z_down = cell.z - rise;
            for off in &ring.offsets {
                let Some(targets) = columns.get(cell.x + off.dx, cell.y + off.dy) else {
                    continue;
                };
                for &(tz, other) in targets {
                    if tz == z_up {
                        if eval_stencil(
                            cell,
                            self.stencil_slice(off.pos_start, off.pos_len),
                            columns,
                        ) {
                            out.push((other, off.cost));
                        }
                    } else if tz == z_down {
                        if eval_stencil(
                            cell,
                            self.stencil_slice(off.neg_start, off.neg_len),
                            columns,
                        ) {
                            out.push((other, off.cost));
                        }
                    }
                }
            }
        }
        out.sort_unstable_by_key(|&(other, cost)| (other, cost.to_bits()));
    }

    /// Exact O(1) adjacency predicate between two existing surface cells without
    /// materializing the full-map CSR table.
    pub(crate) fn are_adjacent(
        &self,
        a: SurfaceCell,
        b: SurfaceCell,
        columns: &ColumnGrid<(i32, u32)>,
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
            let hop = adx.max(ady);
            if hop < 1 || hop > self.base_hop {
                return false;
            }
            if !(adx == 0 || ady == 0 || adx == ady) {
                return false;
            }
            let dir = (dx.signum(), dy.signum());
            let Some(dir_idx) = FLAT_DIRS.iter().position(|&d| d == dir) else {
                return false;
            };
            let h = self.flat_rays[dir_idx][(hop - 1) as usize];
            return eval_stencil(a, self.stencil_slice(h.stencil_start, h.stencil_len), columns);
        }
        let rise = dz.abs();
        if rise > self.max_rise {
            return false;
        }
        let Some(ring) = self.rise_rings.iter().find(|r| r.rise == rise) else {
            return false;
        };
        let Some(off) = ring.offsets.iter().find(|o| o.dx == dx && o.dy == dy) else {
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

pub(crate) fn build_adjacency_with_columns(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    config: GraphConfig,
) -> CsrAdjacency {
    if cells.is_empty() {
        return CsrAdjacency::empty(0);
    }
    let spec = AdjacencySpec::new(config);
    build_adjacency_with_spec(cells, columns, &spec)
}

pub(crate) fn build_adjacency_with_spec(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    spec: &AdjacencySpec,
) -> CsrAdjacency {
    let n = cells.len();
    if n == 0 {
        return CsrAdjacency::empty(0);
    }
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
        let mut edges = Vec::with_capacity(n.saturating_mul(16));
        let mut scratch = Vec::with_capacity(64);
        offsets.push(0u32);
        for &cell in cells {
            spec.neighbors_for_cell(cell, columns, &mut scratch);
            edges.extend_from_slice(&scratch);
            offsets.push(edges.len() as u32);
        }
        return CsrAdjacency { offsets, edges };
    }

    let chunk_size = (n + threads - 1) / threads;
    let chunk_results: Vec<(Vec<u32>, Vec<(u32, f32)>)> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for chunk in cells.chunks(chunk_size) {
            handles.push(scope.spawn(move || {
                let mut counts = Vec::with_capacity(chunk.len());
                let mut local_edges = Vec::with_capacity(chunk.len().saturating_mul(16));
                let mut scratch = Vec::with_capacity(64);
                for &cell in chunk {
                    spec.neighbors_for_cell(cell, columns, &mut scratch);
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

    fn reference_build_adjacency(
        cells: &[SurfaceCell],
        columns: &ColumnGrid<(i32, u32)>,
        config: GraphConfig,
    ) -> Vec<Vec<(u32, f32)>> {
        let mut adjacency = vec![Vec::<(u32, f32)>::new(); cells.len()];
        let vertical = config.max_link_cells.max(1);
        let horizontal = config.horizontal_hop_cells.max(1);
        let base_hop = config.node_spacing_cells.max(1);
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
                let band_lo = z_lo.max(z_mid - 1);
                let band_hi = z_hi.min(z_mid + 1);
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
