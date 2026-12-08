use lingtu_map_io::common::{fast_map_with_capacity, FastHashMap, LtMapPointXyz, MapError, MapResult};

use super::*;

impl SurfaceIndex {
    /// Build a `SurfaceIndex` directly from a 3D point cloud (zero-OctoMap path).
    pub fn build_from_points(
        points: &[LtMapPointXyz],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        validate_build_options(options)?;
        let inv = 1.0 / options.resolution;

        // Small direct-mapped voxel dedup cache removes spatial repeats before hashing.
        const CACHE_LEN: usize = 4096;
        let mut cache = vec![(0u64, 0i32, false); CACHE_LEN];
        let est_cols = (points.len() / 16).clamp(64, 1 << 18);
        let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(est_cols);
        let mut col_coords: Vec<(i32, i32)> = Vec::with_capacity(est_cols);
        let mut col_counts: Vec<u32> = Vec::with_capacity(est_cols);
        let mut entries: Vec<(u32, i32)> = Vec::with_capacity((points.len() / 4).min(1 << 20));

        for pt in points {
            let px = pt.x as f64;
            let py = pt.y as f64;
            let pz = pt.z as f64;
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                continue;
            }
            let fx = (px * inv).floor();
            let fy = (py * inv).floor();
            let fz = (pz * inv).floor();
            if !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fx)
                || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fy)
                || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fz)
            {
                continue;
            }
            let x = fx as i32;
            let y = fy as i32;
            let z = fz as i32;
            let xy = pack_xy(x, y);
            let h = (xy.wrapping_mul(0x9e37_79b9_7f4a_7c15)
                ^ (z as u32 as u64).wrapping_mul(0x517c_c1b7_2722_0a95))
                >> 52;
            let slot = &mut cache[h as usize];
            if slot.2 && slot.0 == xy && slot.1 == z {
                continue;
            }
            *slot = (xy, z, true);

            let col_id = match col_map.get(&xy) {
                Some(&id) => id,
                None => {
                    let id = col_coords.len() as u32;
                    col_map.insert(xy, id);
                    col_coords.push((x, y));
                    col_counts.push(0);
                    id
                }
            };
            col_counts[col_id as usize] += 1;
            entries.push((col_id, z));
        }

        let occupied = ColumnStore::from_entries(col_map, col_coords, &col_counts, &entries)?;
        Self::build_from_occupied(occupied, &[], options)
    }

    /// Build a `SurfaceIndex` from occupied voxel spans and optional known-free spans.
    pub fn build_from_voxels(
        occupied_spans: &[LtMapSurfaceVoxelSpan],
        free_spans: &[LtMapSurfaceVoxelSpan],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        validate_build_options(options)?;
        for b in occupied_spans {
            if b.span <= 0 {
                return Err(MapError::invalid_arg("occupied voxel span must be positive"));
            }
            let _ = b
                .x0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span x overflow"))?;
            let _ = b
                .y0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span y overflow"))?;
            let _ = b
                .z0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span z overflow"))?;
        }
        for b in free_spans {
            if b.span <= 0 {
                return Err(MapError::invalid_arg("free voxel span must be positive"));
            }
            let _ = b
                .x0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span x overflow"))?;
            let _ = b
                .y0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span y overflow"))?;
            let _ = b
                .z0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span z overflow"))?;
        }

        let est_cols = occupied_spans.len().clamp(64, 1 << 18);
        let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(est_cols);
        let mut col_coords: Vec<(i32, i32)> = Vec::with_capacity(est_cols);
        let mut col_counts: Vec<u32> = Vec::with_capacity(est_cols);
        let mut entries: Vec<(u32, i32)> = Vec::with_capacity(occupied_spans.len());

        for b in occupied_spans {
            if b.span == 1 {
                let xy = pack_xy(b.x0, b.y0);
                let col_id = match col_map.get(&xy) {
                    Some(&id) => id,
                    None => {
                        let id = col_coords.len() as u32;
                        col_map.insert(xy, id);
                        col_coords.push((b.x0, b.y0));
                        col_counts.push(0);
                        id
                    }
                };
                col_counts[col_id as usize] += 1;
                entries.push((col_id, b.z0));
            } else {
                for x in b.x0..(b.x0 + b.span) {
                    for y in b.y0..(b.y0 + b.span) {
                        let xy = pack_xy(x, y);
                        let col_id = match col_map.get(&xy) {
                            Some(&id) => id,
                            None => {
                                let id = col_coords.len() as u32;
                                col_map.insert(xy, id);
                                col_coords.push((x, y));
                                col_counts.push(0);
                                id
                            }
                        };
                        col_counts[col_id as usize] += b.span as u32;
                        for z in b.z0..(b.z0 + b.span) {
                            entries.push((col_id, z));
                        }
                    }
                }
            }
        }

        let occupied = ColumnStore::from_entries(col_map, col_coords, &col_counts, &entries)?;
        Self::build_from_occupied(occupied, free_spans, options)
    }

    fn build_from_occupied(
        occupied: ColumnStore,
        free_spans: &[LtMapSurfaceVoxelSpan],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        let resolution = options.resolution;
        let clearance_f = (options.headroom / resolution).ceil();
        let clearance = if clearance_f >= i32::MAX as f64 {
            i32::MAX as i64
        } else {
            clearance_f as i64
        };

        let mut blocks: FastHashMap<u64, Vec<OccupiedLevel>> =
            fast_map_with_capacity((occupied.column_count() / 32).max(16));
        let mut observed_by_z: FastHashMap<i32, Vec<(i32, i32)>> = fast_map_with_capacity(64);
        let mut observed_surfaces = 0usize;

        for (x, y, column) in occupied.iter() {
            let bx = block_coord(x);
            let by = block_coord(y);
            let bit = (((y & 7) << 3) | (x & 7)) as u32;
            let xy_mask = 1u64 << bit;
            let block_levels = blocks.entry(pack_xy(bx, by)).or_default();
            for i in 0..column.len() {
                let z = column[i];
                block_levels.push(OccupiedLevel { z, xy: xy_mask });
                if i + 1 == column.len() || (column[i + 1] as i64 - z as i64) > clearance {
                    observed_by_z.entry(z).or_default().push((x, y));
                    observed_surfaces += 1;
                }
            }
        }

        for levels in blocks.values_mut() {
            levels.sort_unstable_by_key(|l| l.z);
            let mut size = 0usize;
            for i in 0..levels.len() {
                let level = levels[i];
                if size > 0 && levels[size - 1].z == level.z {
                    levels[size - 1].xy |= level.xy;
                } else {
                    levels[size] = level;
                    size += 1;
                }
            }
            levels.truncate(size);
        }

        let mut index = Self {
            occupied,
            inferred: ColumnStore::default(),
            blocks,
            observed_surfaces,
            inferred_surfaces: 0,
            resolution,
            bounded_holes: 0,
            filled_holes: 0,
            free_rejected: 0,
        };

        if options.radius <= 0.0 || options.max_hole_area_m2 <= 0.0 || observed_by_z.is_empty() {
            return Ok(index);
        }

        let max_cells = (options.max_hole_area_m2 / (resolution * resolution) + 1e-7)
            .floor()
            .max(0.0) as usize;
        if max_cells == 0 {
            return Ok(index);
        }

        let mut bands: Vec<ObservedBand> = Vec::with_capacity(observed_by_z.len());
        let mut global_min_x = i32::MAX;
        let mut global_max_x = i32::MIN;
        let mut global_min_y = i32::MAX;
        let mut global_max_y = i32::MIN;
        for (bz, cells) in observed_by_z {
            if cells.is_empty() {
                continue;
            }
            let mut min_x = cells[0].0;
            let mut max_x = min_x;
            let mut min_y = cells[0].1;
            let mut max_y = min_y;
            for &(cx, cy) in &cells[1..] {
                if cx < min_x { min_x = cx; }
                if cx > max_x { max_x = cx; }
                if cy < min_y { min_y = cy; }
                if cy > max_y { max_y = cy; }
            }
            if min_x < global_min_x { global_min_x = min_x; }
            if max_x > global_max_x { global_max_x = max_x; }
            if min_y < global_min_y { global_min_y = min_y; }
            if max_y > global_max_y { global_max_y = max_y; }
            bands.push(ObservedBand {
                z: bz,
                min_x,
                max_x,
                min_y,
                max_y,
                cells,
            });
        }
        if bands.is_empty() {
            return Ok(index);
        }
        bands.sort_unstable_by_key(|b| b.z);

        let z_first = bands.first().unwrap().z;
        let z_last = bands.last().unwrap().z;
        let free_evidence = if free_spans.is_empty() {
            None
        } else {
            Some(FreeEvidence::from_spans(
                free_spans,
                global_min_x,
                global_max_x,
                global_min_y,
                global_max_y,
                z_first,
                z_last,
            ))
        };

        let band = ((options.radius * options.max_slope / resolution).ceil() as i64)
            .saturating_add(1);
        let max_span = 2.0 * options.radius + 1e-7;

        // Merge active [z - band, z + band] intervals clamped to observed Z range.
        let mut active_intervals: Vec<(i32, i32)> = Vec::with_capacity(bands.len());
        for b in &bands {
            let lo_z = (z_first as i64).max(b.z as i64 - band) as i32;
            let hi_z = (z_last as i64).min(b.z as i64 + band) as i32;
            if let Some(last) = active_intervals.last_mut() {
                if (lo_z as i64) <= (last.1 as i64) + 1 {
                    if hi_z > last.1 {
                        last.1 = hi_z;
                    }
                    continue;
                }
            }
            active_intervals.push((lo_z, hi_z));
        }

        let mut grid_val: Vec<i32> = Vec::new();
        // Combined generation state: `slice_occ = 2*g` means observed in slice `g`,
        // `slice_vis = 2*g + 1` means visited empty cell in slice `g`.
        let mut cell_state: Vec<u32> = Vec::new();
        let mut rim_gen: Vec<u32> = Vec::new();
        let mut slice_occ: u32 = 0;
        let mut hole_gen: u32 = 0;

        let mut hole: Vec<[i32; 2]> = Vec::new();
        let mut rim: Vec<[i32; 2]> = Vec::new();
        let mut boundary: Vec<BoundaryPoint> = Vec::new();
        let mut edt_scratch = EdtScratch::default();

        let mut inf_map: FastHashMap<u64, u32> = fast_map_with_capacity(64);
        let mut inf_coords: Vec<(i32, i32)> = Vec::new();
        let mut inf_counts: Vec<u32> = Vec::new();
        let mut inf_entries: Vec<(u32, i32)> = Vec::new();

        let mut lo = 0usize;
        let mut hi = 0usize;
        for (interval_start, interval_end) in active_intervals {
            for z in interval_start..=interval_end {
                while lo < bands.len() && (bands[lo].z as i64) < (z as i64) - band {
                    lo += 1;
                }
                if hi < lo {
                    hi = lo;
                }
                while hi < bands.len() && (bands[hi].z as i64) <= (z as i64) + band {
                    hi += 1;
                }
                if lo >= hi {
                    continue;
                }

                let min_sz = bands[lo].z;
                let max_sz = bands[hi - 1].z;
                if min_sz == max_sz && z != min_sz {
                    continue;
                }
                if (z as i64) < (min_sz as i64) - 1 || (z as i64) > (max_sz as i64) + 1 {
                    continue;
                }

                let mut min_x = bands[lo].min_x;
                let mut max_x = bands[lo].max_x;
                let mut min_y = bands[lo].min_y;
                let mut max_y = bands[lo].max_y;
                for b in &bands[lo + 1..hi] {
                    if b.min_x < min_x { min_x = b.min_x; }
                    if b.max_x > max_x { max_x = b.max_x; }
                    if b.min_y < min_y { min_y = b.min_y; }
                    if b.max_y > max_y { max_y = b.max_y; }
                }
                min_x -= 1;
                min_y -= 1;
                max_x += 1;
                max_y += 1;
                let cols = (max_x as i64 - min_x as i64 + 1) as usize;
                let rows = (max_y as i64 - min_y as i64 + 1) as usize;
                let grid_size = cols
                    .checked_mul(rows)
                    .ok_or_else(|| MapError::overflow("surface slice grid size overflow"))?;

                if grid_val.len() < grid_size {
                    grid_val.resize(grid_size, 0);
                    cell_state.resize(grid_size, 0);
                    rim_gen.resize(grid_size, 0);
                }
                if slice_occ >= u32::MAX - 2 {
                    cell_state.fill(0);
                    slice_occ = 2;
                } else {
                    slice_occ += 2;
                }
                let slice_vis = slice_occ + 1;

                for b in &bands[lo..hi] {
                    let pz = b.z;
                    let abs_dz = (pz as i64 - z as i64).abs();
                    for &(px, py) in &b.cells {
                        let idx = (py - min_y) as usize * cols + (px - min_x) as usize;
                        if cell_state[idx] != slice_occ {
                            cell_state[idx] = slice_occ;
                            grid_val[idx] = pz;
                        } else if abs_dz < (grid_val[idx] as i64 - z as i64).abs() {
                            grid_val[idx] = pz;
                        }
                    }
                }

                for sy in 0..rows {
                    let row_base = sy * cols;
                    for sx in 0..cols {
                        let start_idx = row_base + sx;
                        if cell_state[start_idx] >= slice_occ {
                            continue;
                        }
                        hole.clear();
                        rim.clear();
                        hole.push([sx as i32, sy as i32]);
                        cell_state[start_idx] = slice_vis;

                        hole_gen = hole_gen.wrapping_add(1);
                        if hole_gen == 0 {
                            rim_gen.fill(0);
                            hole_gen = 1;
                        }

                        let mut outside =
                            sx == 0 || sy == 0 || sx + 1 == cols || sy + 1 == rows;
                        let mut reject = outside || hole.len() > max_cells;
                        let mut low_x = sx as i32;
                        let mut high_x = sx as i32;
                        let mut low_y = sy as i32;
                        let mut high_y = sy as i32;

                        let mut next = 0usize;
                        while next < hole.len() && !reject {
                            let [cx_i, cy_i] = hole[next];
                            next += 1;
                            if cx_i < low_x { low_x = cx_i; }
                            if cx_i > high_x { high_x = cx_i; }
                            if cy_i < low_y { low_y = cy_i; }
                            if cy_i > high_y { high_y = cy_i; }
                            let cx = cx_i as usize;
                            let cy = cy_i as usize;
                            if cx == 0 || cy == 0 || cx + 1 == cols || cy + 1 == rows {
                                outside = true;
                            }
                            if outside
                                || hole.len() > max_cells
                                || (high_x - low_x + 1) as f64 * resolution > max_span
                                || (high_y - low_y + 1) as f64 * resolution > max_span
                            {
                                reject = true;
                            }
                            let neighbors = [
                                (cx.wrapping_sub(1), cy, cx > 0),
                                (cx + 1, cy, cx + 1 < cols),
                                (cx, cy.wrapping_sub(1), cy > 0),
                                (cx, cy + 1, cy + 1 < rows),
                            ];
                            for (nx, ny, in_bounds) in neighbors {
                                if !in_bounds {
                                    continue;
                                }
                                let ni = ny * cols + nx;
                                let st = cell_state[ni];
                                if st == slice_occ {
                                    if !reject && rim_gen[ni] != hole_gen {
                                        rim_gen[ni] = hole_gen;
                                        rim.push([nx as i32, ny as i32]);
                                    }
                                } else if st < slice_occ {
                                    cell_state[ni] = slice_vis;
                                    hole.push([nx as i32, ny as i32]);
                                }
                            }
                        }

                        // Drain rejected/exterior component so it is marked visited in this slice.
                        if reject {
                            while next < hole.len() {
                                let [cx_i, cy_i] = hole[next];
                                next += 1;
                                let cx = cx_i as usize;
                                let cy = cy_i as usize;
                                let row_off = cy * cols;
                                if cx > 0 {
                                    let ni = row_off + cx - 1;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([(cx - 1) as i32, cy_i]);
                                    }
                                }
                                if cx + 1 < cols {
                                    let ni = row_off + cx + 1;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([(cx + 1) as i32, cy_i]);
                                    }
                                }
                                if cy > 0 {
                                    let ni = row_off - cols + cx;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([cx_i, (cy - 1) as i32]);
                                    }
                                }
                                if cy + 1 < rows {
                                    let ni = row_off + cols + cx;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([cx_i, (cy + 1) as i32]);
                                    }
                                }
                            }
                            continue;
                        }

                        if outside
                            || hole.len() > max_cells
                            || (high_x - low_x + 1) as f64 * resolution > max_span
                            || (high_y - low_y + 1) as f64 * resolution > max_span
                        {
                            continue;
                        }

                        rim.sort_unstable();
                        let center_x = 0.5 * (low_x + high_x) as f64;
                        let center_y = 0.5 * (low_y + high_y) as f64;
                        boundary.clear();
                        boundary.reserve(rim.len());
                        for p in &rim {
                            let idx = (p[1] as usize) * cols + (p[0] as usize);
                            boundary.push(BoundaryPoint {
                                x: (p[0] as f64 - center_x) * resolution,
                                y: (p[1] as f64 - center_y) * resolution,
                                z: (grid_val[idx] as f64 + 0.5) * resolution,
                            });
                        }

                        let plane = fit_plane(&boundary);
                        if !plane.valid
                            || plane.x.hypot(plane.y) > options.max_slope + 1e-7
                            || plane.rms > 0.35 * resolution
                        {
                            continue;
                        }
                        if boundary
                            .iter()
                            .any(|p| (p.z - plane.at(p.x, p.y)).abs() > 0.6 * resolution)
                        {
                            continue;
                        }

                        let ox = low_x - 1;
                        let oy = low_y - 1;
                        let rw = (high_x - low_x + 3) as usize;
                        let rh = (high_y - low_y + 3) as usize;
                        let use_edt = hole.len() * rim.len() > rw * rh * 2;
                        let mut edt_ready = false;
                        let mut matched = false;
                        let mut filled = false;

                        for &p in &hole {
                            let fitted = plane.at(
                                (p[0] as f64 - center_x) * resolution,
                                (p[1] as f64 - center_y) * resolution,
                            );
                            let level = (fitted / resolution + 1e-7).floor() as i32;
                            if level != z {
                                continue;
                            }
                            matched = true;
                            if use_edt && !edt_ready {
                                compute_exact_rim_dist_sq(
                                    &rim,
                                    ox,
                                    oy,
                                    rw,
                                    rh,
                                    &mut edt_scratch,
                                );
                                edt_ready = true;
                            }
                            let min_d2 = if use_edt {
                                edt_scratch.dist_sq
                                    [(p[1] - oy) as usize * rw + (p[0] - ox) as usize]
                            } else {
                                direct_min_rim_dist_sq(p, &rim)
                            };
                            if (min_d2 as f64).sqrt() * resolution > options.radius + 1e-7 {
                                continue;
                            }
                            let wx = p[0] + min_x;
                            let wy = p[1] + min_y;
                            if let Some(ref free) = free_evidence {
                                if free.is_known_free(wx, wy, level) {
                                    index.free_rejected += 1;
                                    continue;
                                }
                            }
                            if index.occupied(wx, wy, level, level)
                                || !index.headroom_free(wx, wy, level, clearance)
                            {
                                continue;
                            }
                            let xy = pack_xy(wx, wy);
                            let col_id = match inf_map.get(&xy) {
                                Some(&id) => id,
                                None => {
                                    let id = inf_coords.len() as u32;
                                    inf_map.insert(xy, id);
                                    inf_coords.push((wx, wy));
                                    inf_counts.push(0);
                                    id
                                }
                            };
                            inf_counts[col_id as usize] += 1;
                            inf_entries.push((col_id, level));
                            filled = true;
                        }

                        if matched {
                            index.bounded_holes += 1;
                        }
                        if filled {
                            index.filled_holes += 1;
                        }
                    }
                }
            }
        }

        if !inf_entries.is_empty() {
            let inferred =
                ColumnStore::from_entries(inf_map, inf_coords, &inf_counts, &inf_entries)?;
            index.inferred_surfaces = inferred.z_values.len();
            index.inferred = inferred;
        }
        Ok(index)
    }

}
