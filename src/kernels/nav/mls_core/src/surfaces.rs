use std::collections::BTreeMap;

use crate::fast_grid::{fast_set_with_capacity, ColumnGrid, FastHashSet};
use crate::{SurfaceCell, SurfaceConfig, SurfaceMap};

const MAX_LAYER_GRID_AREA: i64 = 4_000_000;
const DENSE_ALWAYS_AREA: i64 = 65_536;
const PARALLEL_CLOSE_CELLS: usize = 2048;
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
    let columns = ColumnGrid::from_sorted_z(occupied_sorted);
    let mut observed = Vec::with_capacity(occupied_sorted.len() / 2 + 1);
    let mut by_z: BTreeMap<i32, Vec<(i32, i32)>> = BTreeMap::new();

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
            if k + 1 == j || occupied_sorted[k + 1].z - z > config.clearance_cells {
                observed.push(SurfaceCell::new(cx, cy, z));
                by_z.entry(z).or_default().push((cx, cy));
            }
        }
        i = j;
    }
    // `occupied_sorted` is already in strict `(x, y, z)` order, so `observed` is already sorted.
    let inferred = close_holes(&columns, known_free, &by_z, config);
    (SurfaceMap { observed, inferred }, columns)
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

fn close_layer(
    z: i32,
    layer: &[(i32, i32)],
    adj_lo: &[(i32, i32)],
    adj_hi: &[(i32, i32)],
    passes: usize,
    columns: &ColumnGrid<i32>,
    known_free_set: &FastHashSet<SurfaceCell>,
    clearance_cells: i32,
    buffers: &mut BitBuffers,
    inferred: &mut Vec<SurfaceCell>,
) {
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
    let emit_x0 = min_x - pad;
    let emit_x1 = max_x + pad;
    let emit_y0 = min_y - pad;
    let emit_y1 = max_y + pad;
    // Extra `pad` halo lets adjacent z +- 1 slope anchors survive `passes` rounds of border erosion.
    let buf_pad = (2 * passes + 1) as i32;
    let gx0 = min_x - buf_pad;
    let gy0 = min_y - buf_pad;
    let gx1 = max_x + buf_pad;
    let gy1 = max_y + buf_pad;
    let span_x = i64::from(max_x) - i64::from(min_x) + 1 + 2 * i64::from(buf_pad);
    let span_y = i64::from(max_y) - i64::from(min_y) + 1 + 2 * i64::from(buf_pad);
    let area = span_x.saturating_mul(span_y);

    // Density-gated choice: bit-packed dense processes 64 cells per word, so it
    // wins whenever the bounding box fits in L1 or its word count is proportional
    // to layer occupancy; huge ultra-sparse spans fall back to HashSet.
    let use_dense = area > 0
        && area <= MAX_LAYER_GRID_AREA
        && (area <= DENSE_ALWAYS_AREA || (area as usize / 64) <= layer.len().saturating_mul(64));

    if use_dense {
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

        // Dilate `passes` rounds (4-connected), maintaining zero padding bits >= w.
        for _ in 0..passes {
            for row in 0..h {
                let row_off = row * words_per_row;
                let has_up = row > 0;
                let has_down = row + 1 < h;
                for wi in 0..words_per_row {
                    let cur = buffers.buf_a[row_off + wi];
                    let from_left = (cur << 1)
                        | if wi > 0 {
                            buffers.buf_a[row_off + wi - 1] >> 63
                        } else {
                            0
                        };
                    let from_right = (cur >> 1)
                        | if wi + 1 < words_per_row {
                            buffers.buf_a[row_off + wi + 1] << 63
                        } else {
                            0
                        };
                    let from_up = if has_up {
                        buffers.buf_a[row_off - words_per_row + wi]
                    } else {
                        0
                    };
                    let from_down = if has_down {
                        buffers.buf_a[row_off + words_per_row + wi]
                    } else {
                        0
                    };
                    let mut v = cur | from_left | from_right | from_up | from_down;
                    if wi + 1 == words_per_row {
                        v &= last_word_mask;
                    }
                    buffers.buf_b[row_off + wi] = v;
                }
            }
            std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
        }

        // Anchor adjacent z +- 1 slope cells AFTER dilation (never dilated) so <= passes-wide
        // ramp quantization seams survive erosion without bridging 2*passes-wide open trenches.
        for adj in [adj_lo, adj_hi] {
            for &(x, y) in adj {
                if x < gx0 || x > gx1 || y < gy0 || y > gy1 {
                    continue;
                }
                let row = (y - gy0) as usize;
                let col = (x - gx0) as usize;
                let wi = row * words_per_row + (col >> 6);
                let bit = 1u64 << (col & 63);
                buffers.buf_a[wi] |= bit;
                buffers.orig_mask[wi] |= bit;
            }
        }

        // Erode `passes` rounds (4-connected). Border rows 0 and h-1 stay zero;
        // border cols 0 and w-1 are cleared automatically by shift-in zeros and
        // the zero-padding invariant on bits >= w.
        for _ in 0..passes {
            if h > 0 {
                buffers.buf_b[..words_per_row].fill(0);
                if h > 1 {
                    let last_row = (h - 1) * words_per_row;
                    buffers.buf_b[last_row..last_row + words_per_row].fill(0);
                }
            }
            for row in 1..h.saturating_sub(1) {
                let row_off = row * words_per_row;
                for wi in 0..words_per_row {
                    let cur = buffers.buf_a[row_off + wi];
                    let from_left = (cur << 1)
                        | if wi > 0 {
                            buffers.buf_a[row_off + wi - 1] >> 63
                        } else {
                            0
                        };
                    let from_right = (cur >> 1)
                        | if wi + 1 < words_per_row {
                            buffers.buf_a[row_off + wi + 1] << 63
                        } else {
                            0
                        };
                    let from_up = buffers.buf_a[row_off - words_per_row + wi];
                    let from_down = buffers.buf_a[row_off + words_per_row + wi];
                    buffers.buf_b[row_off + wi] =
                        cur & from_left & from_right & from_up & from_down;
                }
            }
            std::mem::swap(&mut buffers.buf_a, &mut buffers.buf_b);
        }

        for row in 0..h {
            let row_off = row * words_per_row;
            let y = gy0 + row as i32;
            for wi in 0..words_per_row {
                let mut diff = buffers.buf_a[row_off + wi] & !buffers.orig_mask[row_off + wi];
                let col_base = wi << 6;
                while diff != 0 {
                    let bit = diff.trailing_zeros() as usize;
                    diff &= diff - 1;
                    let col = col_base + bit;
                    let x = gx0 + col as i32;
                    if x < emit_x0 || x > emit_x1 || y < emit_y0 || y > emit_y1 {
                        continue;
                    }
                    let candidate = SurfaceCell::new(x, y, z);
                    if (!known_free_set.is_empty() && known_free_set.contains(&candidate))
                        || !is_standable(candidate, columns, clearance_cells)
                        || !has_support(columns, x, y, z)
                    {
                        continue;
                    }
                    inferred.push(candidate);
                }
            }
        }
    } else {
        // Sparse fallback for extreme coordinate spans or ultra-sparse layers.
        let mut original = fast_set_with_capacity(layer.len());
        for &xy in layer {
            original.insert(xy);
        }
        let min_bx = min_x - buf_pad;
        let max_bx = max_x + buf_pad;
        let min_by = min_y - buf_pad;
        let max_by = max_y + buf_pad;
        let mut closed = original.clone();
        for _ in 0..passes {
            let mut next = closed.clone();
            for &(x, y) in &closed {
                for (nx, ny) in neighbors(x, y) {
                    if nx >= min_bx && nx <= max_bx && ny >= min_by && ny <= max_by {
                        next.insert((nx, ny));
                    }
                }
            }
            closed = next;
        }
        for adj in [adj_lo, adj_hi] {
            for &(x, y) in adj {
                if x >= min_bx && x <= max_bx && y >= min_by && y <= max_by {
                    original.insert((x, y));
                    closed.insert((x, y));
                }
            }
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
        for (x, y) in closed.difference(&original) {
            if *x < emit_x0 || *x > emit_x1 || *y < emit_y0 || *y > emit_y1 {
                continue;
            }
            let candidate = SurfaceCell::new(*x, *y, z);
            if (!known_free_set.is_empty() && known_free_set.contains(&candidate))
                || !is_standable(candidate, columns, clearance_cells)
                || !has_support(columns, *x, *y, z)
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
    let mut layers: Vec<(i32, &[(i32, i32)], &[(i32, i32)], &[(i32, i32)])> = by_z
        .iter()
        .filter(|(_, layer)| layer.len() >= 2)
        .map(|(&z, layer)| {
            let adj_lo = by_z.get(&(z - 1)).map_or(&[][..], Vec::as_slice);
            let adj_hi = by_z.get(&(z + 1)).map_or(&[][..], Vec::as_slice);
            (z, layer.as_slice(), adj_lo, adj_hi)
        })
        .collect();
    if layers.is_empty() {
        return Vec::new();
    }
    let total_cells: usize = layers.iter().map(|(_, l, _, _)| l.len()).sum();
    let threads = if layers.len() >= 2 && total_cells >= PARALLEL_CLOSE_CELLS {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
        let env_val = std::env::var(MLS_THREADS_ENV).ok();
        close_thread_budget(hw, env_val.as_deref())
            .min(layers.len())
            .max(1)
    } else {
        1
    };

    let mut inferred = if threads <= 1 {
        let mut buffers = BitBuffers::new();
        let mut out = Vec::new();
        for (z, layer, adj_lo, adj_hi) in layers {
            close_layer(
                z,
                layer,
                adj_lo,
                adj_hi,
                passes,
                columns,
                &known_free_set,
                config.clearance_cells,
                &mut buffers,
                &mut out,
            );
        }
        out
    } else {
        // Balance large floor layers across workers via descending size + stride assignment.
        layers.sort_unstable_by(|a, b| b.1.len().cmp(&a.1.len()));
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
                        let (z, layer, adj_lo, adj_hi) = layers_ref[idx];
                        close_layer(
                            z,
                            layer,
                            adj_lo,
                            adj_hi,
                            passes,
                            columns,
                            known_ref,
                            clearance,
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

    inferred.sort_unstable();
    inferred.dedup();
    inferred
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

#[inline]
fn has_support(columns: &ColumnGrid<i32>, x: i32, y: i32, z: i32) -> bool {
    for dx in -3..=3 {
        for dy in -3..=3 {
            if columns
                .get(x + dx, y + dy)
                .is_some_and(|levels| levels.iter().any(|&occupied| (occupied - z).abs() <= 3))
            {
                return true;
            }
        }
    }
    false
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
                        || !has_support(columns, x, y, z)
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
}
