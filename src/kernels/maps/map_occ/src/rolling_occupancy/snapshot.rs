//! Point queries, observed-free checks, 2D projections, and packed occupancy snapshots.

use lingtu_map_io::common::{CloudSlice, MapError, MapResult};

use super::*;

impl RollingOccupancyGrid {
    pub fn state_at(&self, x_m: f64, y_m: f64, z_m: f64) -> u8 {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return OCCUPANCY_UNKNOWN;
        };
        let physical = self.physical_index(coord);
        self.state_for(&self.cells[physical])
    }

    pub fn occupancy_probability(&self, x_m: f64, y_m: f64, z_m: f64) -> f64 {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return 0.5;
        };
        let cell = &self.cells[self.physical_index(coord)];
        if cell.observed {
            probability(cell.log_odds)
        } else {
            0.5
        }
    }

    #[inline]
    pub fn contains(&self, x_m: f64, y_m: f64, z_m: f64) -> bool {
        self.state_at(x_m, y_m, z_m) == OCCUPANCY_OCCUPIED
    }

    pub fn inflated_contains(&self, x_m: f64, y_m: f64, z_m: f64) -> bool {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return true;
        };
        bit_set(&self.inflated_bits, self.physical_index(coord))
    }

    pub fn observed_free_params(&self, voxel_size_m: f32) -> MapResult<LtMapObservedFreeParams> {
        if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 {
            return Err(MapError::invalid_arg(
                "surface voxel size must be finite and positive",
            ));
        }
        let res = self.config.resolution_m;
        let half_m = (voxel_size_m as f64) * 0.49999;
        let max_x_m = self.origin_x_m + (self.config.size_x as f64) * res;
        let max_y_m = self.origin_y_m + (self.config.size_y as f64) * res;
        let max_z_m = self.origin_z_m + (self.config.size_z as f64) * res;
        let key_range = |origin_m: f64, max_m: f64| -> (i32, i32) {
            let lo_m = origin_m + half_m;
            let hi_m = max_m - half_m;
            if lo_m > hi_m {
                return (1, 0);
            }
            let voxel_m = voxel_size_m as f64;
            let lo_k = (lo_m / voxel_m).floor() - 2.0;
            let hi_k = (hi_m / voxel_m).ceil() + 2.0;
            (
                lo_k.clamp(i32::MIN as f64, i32::MAX as f64) as i32,
                hi_k.clamp(i32::MIN as f64, i32::MAX as f64) as i32,
            )
        };
        let (min_key_x, max_key_x) = key_range(self.origin_x_m, max_x_m);
        let (min_key_y, max_key_y) = key_range(self.origin_y_m, max_y_m);
        let (min_key_z, max_key_z) = key_range(self.origin_z_m, max_z_m);
        Ok(LtMapObservedFreeParams {
            half_m,
            min_bound_x: self.origin_x_m + MAP_BOUNDARY_EPSILON,
            min_bound_y: self.origin_y_m + MAP_BOUNDARY_EPSILON,
            min_bound_z: self.origin_z_m + MAP_BOUNDARY_EPSILON,
            max_bound_x: max_x_m - MAP_BOUNDARY_EPSILON,
            max_bound_y: max_y_m - MAP_BOUNDARY_EPSILON,
            max_bound_z: max_z_m - MAP_BOUNDARY_EPSILON,
            map_min_x: (self.origin_x_m / res).round() as i64,
            map_min_y: (self.origin_y_m / res).round() as i64,
            map_min_z: (self.origin_z_m / res).round() as i64,
            min_key_x,
            max_key_x,
            min_key_y,
            max_key_y,
            min_key_z,
            max_key_z,
        })
    }

    #[inline]
    pub fn is_center_free_with_params(
        &self,
        p: &LtMapObservedFreeParams,
        x_m: f64,
        y_m: f64,
        z_m: f64,
    ) -> bool {
        let x_lo = x_m - p.half_m;
        let y_lo = y_m - p.half_m;
        let z_lo = z_m - p.half_m;
        let x_hi = x_m + p.half_m;
        let y_hi = y_m + p.half_m;
        let z_hi = z_m + p.half_m;
        if !(x_lo >= p.min_bound_x
            && x_hi <= p.max_bound_x
            && y_lo >= p.min_bound_y
            && y_hi <= p.max_bound_y
            && z_lo >= p.min_bound_z
            && z_hi <= p.max_bound_z)
        {
            return false;
        }
        let res = self.config.resolution_m;
        let lx0 = (x_lo / res).floor() as i64 - p.map_min_x;
        let ly0 = (y_lo / res).floor() as i64 - p.map_min_y;
        let lz0 = (z_lo / res).floor() as i64 - p.map_min_z;
        let lx1 = (x_hi / res).floor() as i64 - p.map_min_x;
        let ly1 = (y_hi / res).floor() as i64 - p.map_min_y;
        let lz1 = (z_hi / res).floor() as i64 - p.map_min_z;
        let sx = self.config.size_x;
        let sy = self.config.size_y;
        let sz = self.config.size_z;
        if lx0 < 0
            || lx1 >= sx as i64
            || ly0 < 0
            || ly1 >= sy as i64
            || lz0 < 0
            || lz1 >= sz as i64
        {
            return false;
        }
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let rx = self.ring_x;
        let ry = self.ring_y;
        let rz = self.ring_z;
        for iz in (lz0 as i32)..=(lz1 as i32) {
            let mut pz = iz + rz;
            if pz >= sz {
                pz -= sz;
            }
            let z_off = (pz as usize) * plane;
            for iy in (ly0 as i32)..=(ly1 as i32) {
                let mut py = iy + ry;
                if py >= sy {
                    py -= sy;
                }
                let row_off = z_off + (py as usize) * sx_u;
                for ix in (lx0 as i32)..=(lx1 as i32) {
                    let mut px = ix + rx;
                    if px >= sx {
                        px -= sx;
                    }
                    if !bit_set(&self.known_free_bits, row_off + px as usize) {
                        return false;
                    }
                }
            }
        }
        true
    }

    pub fn observed_free_voxels(
        &self,
        centers: &CloudSlice<'_>,
        voxel_size_m: f32,
    ) -> MapResult<Vec<u8>> {
        let params = self.observed_free_params(voxel_size_m)?;
        let mut out = vec![0u8; centers.point_count];
        for i in 0..centers.point_count {
            let (x, y, z) = centers.read_f64_checked(i)?;
            if self.is_center_free_with_params(&params, x, y, z) {
                out[i] = 1;
            }
        }
        Ok(out)
    }

    pub fn snapshot(&self) -> RollingOccupancySnapshot {
        let n = self.cells.len();
        let mut state = vec![OCCUPANCY_UNKNOWN; n];
        let mut log_odds_q8 = vec![0i16; n];
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        for_each_set_bit(&self.observed_bits, n, |physical| {
            let logical = self.physical_to_logical(physical);
            let idx = ((logical.z as usize) * sy + (logical.y as usize)) * sx + (logical.x as usize);
            let cell = &self.cells[physical];
            state[idx] = self.state_for(cell);
            log_odds_q8[idx] = quantize_log_odds(cell.log_odds);
        });
        RollingOccupancySnapshot {
            frame_id: self.frame_id.clone(),
            stamp_ns: self.stamp_ns,
            generation: self.generation,
            resolution_m: self.config.resolution_m,
            size_x: self.config.size_x,
            size_y: self.config.size_y,
            size_z: self.config.size_z,
            origin_x_m: self.origin_x_m,
            origin_y_m: self.origin_y_m,
            origin_z_m: self.origin_z_m,
            state,
            log_odds_q8,
        }
    }

    pub fn project_2d(&self, min_z_m: f64, max_z_m: f64) -> MapResult<RollingProject2DResult> {
        if !min_z_m.is_finite() || !max_z_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy projection z bounds must be finite",
            ));
        }
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let mut data = vec![-1.0_f32; sy * sx];
        let inv_res = 1.0 / self.config.resolution_m;
        let max_z_d = self.config.size_z as f64;
        let min_layer = ((min_z_m - self.origin_z_m) * inv_res - 0.5)
            .ceil()
            .clamp(0.0, max_z_d) as i32;
        let max_layer_excl = (((max_z_m - self.origin_z_m) * inv_res - 0.5).floor() + 1.0)
            .clamp(0.0, max_z_d) as i32;
        if min_layer >= max_layer_excl {
            return Ok(RollingProject2DResult {
                rows: self.config.size_y,
                cols: self.config.size_x,
                resolution: self.config.resolution_m,
                origin_x: self.origin_x_m,
                origin_y: self.origin_y_m,
                data,
            });
        }

        let plane = sx * sy;
        let ring_x = self.ring_x as usize;
        let first_len = sx - ring_x;

        let project_span = |mut phys_bit: usize,
                            mut logical_x: usize,
                            mut count: usize,
                            dst_row: &mut [f32]| {
            while count > 0 {
                let word_idx = phys_bit / BITS_PER_WORD;
                let bit_off = phys_bit % BITS_PER_WORD;
                let chunk = count.min(BITS_PER_WORD - bit_off);
                let mask = if chunk == BITS_PER_WORD {
                    !0u64
                } else {
                    (1u64 << chunk) - 1
                };
                let mut occ = (self.measured_occupied_bits[word_idx] >> bit_off) & mask;
                let mut free = (self.known_free_bits[word_idx] >> bit_off) & mask;
                if (occ | free) != 0 {
                    while occ != 0 {
                        let bit = occ.trailing_zeros() as usize;
                        dst_row[logical_x + bit] = 100.0;
                        occ &= occ - 1;
                    }
                    while free != 0 {
                        let bit = free.trailing_zeros() as usize;
                        let cell_val = &mut dst_row[logical_x + bit];
                        if *cell_val < 0.0 {
                            *cell_val = 0.0;
                        }
                        free &= free - 1;
                    }
                }
                phys_bit += chunk;
                logical_x += chunk;
                count -= chunk;
            }
        };

        for lz in min_layer..max_layer_excl {
            let mut pz = lz + self.ring_z;
            if pz >= self.config.size_z {
                pz -= self.config.size_z;
            }
            let phys_plane = (pz as usize) * plane;
            for ly in 0..self.config.size_y {
                let mut py = ly + self.ring_y;
                if py >= self.config.size_y {
                    py -= self.config.size_y;
                }
                let phys_row = phys_plane + (py as usize) * sx;
                let dst_start = (ly as usize) * sx;
                let dst_row = &mut data[dst_start..dst_start + sx];
                project_span(phys_row + ring_x, 0, first_len, dst_row);
                if ring_x > 0 {
                    project_span(phys_row, first_len, ring_x, dst_row);
                }
            }
        }

        Ok(RollingProject2DResult {
            rows: self.config.size_y,
            cols: self.config.size_x,
            resolution: self.config.resolution_m,
            origin_x: self.origin_x_m,
            origin_y: self.origin_y_m,
            data,
        })
    }

    pub fn inflated_snapshot(&self) -> RollingInflatedSnapshot {
        let packed_len = packed_byte_count(self.cells.len());
        let mut occupied_bits = vec![0u8; packed_len];
        let mut measured_occupied_bits = vec![0u8; packed_len];
        let mut known_free_bits = vec![0u8; packed_len];

        let pack = |physical_bits: &[u64], logical_bits: &mut [u8]| {
            if self.ring_x == 0 && self.ring_y == 0 && self.ring_z == 0 {
                let mut byte = 0usize;
                for &word in physical_bits {
                    let mut shift = 0u32;
                    while shift < 64 && byte < logical_bits.len() {
                        logical_bits[byte] = (word >> shift) as u8;
                        byte += 1;
                        shift += 8;
                    }
                }
                return;
            }
            let sx = self.config.size_x as usize;
            let sy = self.config.size_y as usize;
            let plane = sx * sy;
            let ring_x = self.ring_x as usize;
            let first_len = sx - ring_x;
            for lz in 0..self.config.size_z {
                let mut pz = lz + self.ring_z;
                if pz >= self.config.size_z {
                    pz -= self.config.size_z;
                }
                let phys_plane = (pz as usize) * plane;
                let log_plane = (lz as usize) * plane;
                for ly in 0..self.config.size_y {
                    let mut py = ly + self.ring_y;
                    if py >= self.config.size_y {
                        py -= self.config.size_y;
                    }
                    let phys_row = phys_plane + (py as usize) * sx;
                    let log_row = log_plane + (ly as usize) * sx;
                    copy_bit_span(
                        physical_bits,
                        phys_row + ring_x,
                        logical_bits,
                        log_row,
                        first_len,
                    );
                    if ring_x > 0 {
                        copy_bit_span(
                            physical_bits,
                            phys_row,
                            logical_bits,
                            log_row + first_len,
                            ring_x,
                        );
                    }
                }
            }
        };

        pack(&self.inflated_bits, &mut occupied_bits);
        pack(&self.measured_occupied_bits, &mut measured_occupied_bits);
        pack(&self.known_free_bits, &mut known_free_bits);

        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let mut hit_bounds = Vec::with_capacity(self.hit_bounds.len());
        for (&physical, &stored) in &self.hit_bounds {
            if !bit_set(&self.measured_occupied_bits, physical) {
                continue;
            }
            let logical = self.physical_to_logical(physical);
            let mut b = stored;
            b.cell_index = (((logical.z as usize) * sy + (logical.y as usize)) * sx
                + (logical.x as usize)) as u32;
            hit_bounds.push(b);
        }

        RollingInflatedSnapshot {
            frame_id: self.frame_id.clone(),
            stamp_ns: self.stamp_ns,
            generation: self.generation,
            resolution_m: self.config.resolution_m,
            size_x: self.config.size_x,
            size_y: self.config.size_y,
            size_z: self.config.size_z,
            origin_x_m: self.origin_x_m,
            origin_y_m: self.origin_y_m,
            origin_z_m: self.origin_z_m,
            occupied_cells: count_set_bits(&self.inflated_bits),
            occupied_bits,
            measured_occupied_bits,
            known_free_bits,
            hit_bounds,
        }
    }

    pub fn observed_cells(&self) -> RollingOccupancyCellChunk {
        let mut indices = Vec::with_capacity(count_set_bits(&self.observed_bits));
        for_each_set_bit(&self.observed_bits, self.cells.len(), |p| indices.push(p));
        self.chunk_from_physical_indices(&indices, self.stamp_ns, self.generation)
    }

    #[inline]
    pub fn last_rolled_out(&self) -> RollingOccupancyCellChunk {
        self.last_rolled_out.clone()
    }

    #[inline]
    pub fn last_stats(&self) -> LtMapRollingOccUpdateStats {
        self.last_stats
    }

    #[inline]
    pub fn config(&self) -> LtMapRollingOccConfig {
        self.config
    }

    #[inline]
    pub fn generation(&self) -> u64 {
        self.generation
    }
}
