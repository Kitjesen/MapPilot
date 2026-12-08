use std::fmt::Write as _;

use lingtu_map_io::common::{format_f64_json, json_escape_into, MapError, MapResult};

use super::*;

impl SurfaceIndex {
    #[inline]
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline]
    pub fn observed_surfaces(&self) -> usize {
        self.observed_surfaces
    }

    #[inline]
    pub fn inferred_surfaces(&self) -> usize {
        self.inferred_surfaces
    }

    #[inline]
    pub fn stats(&self) -> LtMapSurfaceStats {
        LtMapSurfaceStats {
            observed_surfaces: self.observed_surfaces,
            inferred_surfaces: self.inferred_surfaces,
            bounded_holes: self.bounded_holes,
            filled_holes: self.filled_holes,
            free_rejected: self.free_rejected,
            resolution: self.resolution,
        }
    }

    pub fn below(&self, x: i32, y: i32, z: i32) -> Option<i32> {
        let levels = self.occupied.get(x, y)?;
        let pos = levels.partition_point(|&v| v < z);
        if pos == 0 {
            None
        } else {
            Some(levels[pos - 1])
        }
    }

    pub fn occupied(&self, x: i32, y: i32, min_z: i32, max_z: i32) -> bool {
        let Some(levels) = self.occupied.get(x, y) else {
            return false;
        };
        let pos = levels.partition_point(|&v| v < min_z);
        pos < levels.len() && levels[pos] <= max_z
    }

    pub fn inferred(&self, x: i32, y: i32, min_z: i32, max_z: i32) -> bool {
        let Some(levels) = self.inferred.get(x, y) else {
            return false;
        };
        let pos = levels.partition_point(|&v| v < min_z);
        pos < levels.len() && levels[pos] <= max_z
    }

    #[inline]
    pub(super) fn headroom_free(&self, x: i32, y: i32, z: i32, clearance: i64) -> bool {
        if clearance <= 0 || z == i32::MAX {
            return true;
        }
        let min_z = z + 1;
        let max_z = (z as i64 + clearance).min(i32::MAX as i64) as i32;
        !self.occupied(x, y, min_z, max_z)
    }

    pub fn region_occupied(
        &self,
        min_x: i32,
        min_y: i32,
        max_x: i32,
        max_y: i32,
        min_z: i32,
        max_z: i32,
    ) -> bool {
        if min_x > max_x || min_y > max_y || min_z > max_z {
            return false;
        }
        let bx0 = block_coord(min_x);
        let bx1 = block_coord(max_x);
        let by0 = block_coord(min_y);
        let by1 = block_coord(max_y);
        for bx in bx0..=bx1 {
            let x0 = (min_x as i64 - (bx as i64) * 8).max(0) as u32;
            let x1 = (max_x as i64 - (bx as i64) * 8).min(7) as u32;
            let row = ((1u64 << (x1 - x0 + 1)) - 1) << x0;
            for by in by0..=by1 {
                let Some(levels) = self.blocks.get(&pack_xy(bx, by)) else {
                    continue;
                };
                let mut idx = levels.partition_point(|l| l.z < min_z);
                if idx >= levels.len() || levels[idx].z > max_z {
                    continue;
                }
                let y0 = (min_y as i64 - (by as i64) * 8).max(0) as u32;
                let y1 = (max_y as i64 - (by as i64) * 8).min(7) as u32;
                let mut mask = 0u64;
                for ry in y0..=y1 {
                    mask |= row << (8 * ry);
                }
                while idx < levels.len() && levels[idx].z <= max_z {
                    if (levels[idx].xy & mask) != 0 {
                        return true;
                    }
                    idx += 1;
                }
            }
        }
        false
    }

    pub fn height(&self, expected: [f64; 3], tolerance: f64) -> MapResult<Option<f64>> {
        if !expected[0].is_finite()
            || !expected[1].is_finite()
            || !expected[2].is_finite()
            || !tolerance.is_finite()
            || tolerance < 0.0
        {
            return Err(MapError::invalid_arg(
                "surface height query requires finite coordinates and non-negative tolerance",
            ));
        }
        let fx = (expected[0] / self.resolution).floor();
        let fy = (expected[1] / self.resolution).floor();
        let flow = ((expected[2] - tolerance) / self.resolution).floor() - 1.0;
        let fhigh = ((expected[2] + tolerance) / self.resolution).floor();
        if !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fx)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fy)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&flow)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fhigh)
        {
            return Ok(None);
        }
        let x = fx as i32;
        let y = fy as i32;
        let low = flow as i32;
        let high = fhigh as i32;

        let mut result: Option<f64> = None;
        for (columns, is_occupied) in [(&self.occupied, true), (&self.inferred, false)] {
            let Some(levels) = columns.get(x, y) else {
                continue;
            };
            let mut i = levels.partition_point(|&v| v < low);
            while i < levels.len() && levels[i] <= high {
                if is_occupied && i + 1 < levels.len() && levels[i + 1] == levels[i] + 1 {
                    i += 1;
                    continue;
                }
                let lo_m = levels[i] as f64 * self.resolution;
                let hi_m = (levels[i] as i64 + 1) as f64 * self.resolution;
                let z = expected[2].clamp(lo_m, hi_m);
                if (z - expected[2]).abs() > tolerance + 1e-7 {
                    i += 1;
                    continue;
                }
                if z == expected[2] {
                    return Ok(Some(z));
                }
                match result {
                    None => result = Some(z),
                    Some(prev) if (z - expected[2]).abs() < (prev - expected[2]).abs() => {
                        result = Some(z);
                    }
                    _ => {}
                }
                i += 1;
            }
        }
        Ok(result)
    }

    pub fn surfaces(&self, headroom: f64) -> MapResult<Vec<LtMapSurfaceCell>> {
        if !headroom.is_finite() || headroom < 0.0 {
            return Err(MapError::invalid_arg("surface headroom must be non-negative"));
        }
        let clearance_f = (headroom / self.resolution).ceil();
        let clearance = if clearance_f >= i32::MAX as f64 {
            i32::MAX as i64
        } else {
            clearance_f as i64
        };
        let mut points = Vec::with_capacity(self.observed_surfaces + self.inferred_surfaces);
        for (x, y, levels) in self.occupied.iter() {
            for i in 0..levels.len() {
                if i + 1 == levels.len() || (levels[i + 1] as i64 - levels[i] as i64) > clearance {
                    points.push(LtMapSurfaceCell { x, y, z: levels[i] });
                }
            }
        }
        for (x, y, levels) in self.inferred.iter() {
            for &z in levels {
                points.push(LtMapSurfaceCell { x, y, z });
            }
        }
        points.sort_unstable();
        points.dedup();
        Ok(points)
    }

    pub fn inferred_points(&self) -> Vec<LtMapSurfaceCell> {
        let mut points = Vec::with_capacity(self.inferred_surfaces);
        for (x, y, levels) in self.inferred.iter() {
            for &z in levels {
                points.push(LtMapSurfaceCell { x, y, z });
            }
        }
        points.sort_unstable();
        points
    }

    /// Encode using the exact `SurfaceIndex::write` / `BinaryWriter` little-endian layout.
    pub fn encode_binary(&self) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&self.resolution.to_le_bytes());
        out.extend_from_slice(&(self.observed_surfaces as u64).to_le_bytes());
        out.extend_from_slice(&(self.inferred_surfaces as u64).to_le_bytes());
        out.extend_from_slice(&(self.bounded_holes as u64).to_le_bytes());
        out.extend_from_slice(&(self.filled_holes as u64).to_le_bytes());
        out.extend_from_slice(&(self.free_rejected as u64).to_le_bytes());

        for columns in [&self.occupied, &self.inferred] {
            let mut order: Vec<usize> = (0..columns.coords.len()).collect();
            order.sort_unstable_by_key(|&i| columns.coords[i]);
            out.extend_from_slice(&(order.len() as u64).to_le_bytes());
            for i in order {
                let (x, y) = columns.coords[i];
                let (off, len) = columns.ranges[i];
                let start = off as usize;
                let levels = &columns.z_values[start..start + len as usize];
                out.extend_from_slice(&x.to_le_bytes());
                out.extend_from_slice(&y.to_le_bytes());
                out.extend_from_slice(&(levels.len() as u64).to_le_bytes());
                for &z in levels {
                    out.extend_from_slice(&z.to_le_bytes());
                }
            }
        }

        let mut block_keys: Vec<(i32, i32, u64)> = self
            .blocks
            .keys()
            .map(|&k| ((k >> 32) as u32 as i32, k as u32 as i32, k))
            .collect();
        block_keys.sort_unstable_by_key(|&(bx, by, _)| (bx, by));
        out.extend_from_slice(&(block_keys.len() as u64).to_le_bytes());
        for (bx, by, key) in block_keys {
            let levels = &self.blocks[&key];
            out.extend_from_slice(&bx.to_le_bytes());
            out.extend_from_slice(&by.to_le_bytes());
            out.extend_from_slice(&(levels.len() as u64).to_le_bytes());
            for l in levels {
                out.extend_from_slice(&l.z.to_le_bytes());
                out.extend_from_slice(&l.xy.to_le_bytes());
            }
        }
        out
    }

    /// Decode from the exact `SurfaceIndex::write` / `BinaryReader` little-endian layout.
    pub fn decode_binary(bytes: &[u8]) -> MapResult<Self> {
        let mut pos = 0usize;
        let read_u64 = |pos: &mut usize| -> MapResult<u64> {
            let slice = bytes
                .get(*pos..*pos + 8)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 8;
            Ok(u64::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_f64 = |pos: &mut usize| -> MapResult<f64> {
            let slice = bytes
                .get(*pos..*pos + 8)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 8;
            Ok(f64::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_i32 = |pos: &mut usize| -> MapResult<i32> {
            let slice = bytes
                .get(*pos..*pos + 4)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 4;
            Ok(i32::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_count = |pos: &mut usize, min_bytes: usize| -> MapResult<usize> {
            let count = read_u64(pos)?;
            let remaining = bytes.len() - *pos;
            if count > (remaining / min_bytes) as u64 {
                return Err(MapError::format("truncated prepared surface"));
            }
            Ok(count as usize)
        };

        let resolution = read_f64(&mut pos)?;
        if !resolution.is_finite() || resolution <= 0.0 {
            return Err(MapError::format("invalid prepared surface resolution"));
        }
        let observed_surfaces = read_u64(&mut pos)? as usize;
        let inferred_surfaces = read_u64(&mut pos)? as usize;
        let bounded_holes = read_u64(&mut pos)? as usize;
        let filled_holes = read_u64(&mut pos)? as usize;
        let free_rejected = read_u64(&mut pos)? as usize;

        let mut read_columns = || -> MapResult<ColumnStore> {
            let count = read_count(&mut pos, 16)?;
            let mut index = fast_map_with_capacity(count);
            let mut coords = Vec::with_capacity(count);
            let mut ranges = Vec::with_capacity(count);
            let mut z_values = Vec::new();
            for _ in 0..count {
                let x = read_i32(&mut pos)?;
                let y = read_i32(&mut pos)?;
                let len = read_count(&mut pos, 4)?;
                let start = z_values.len();
                if start + len > u32::MAX as usize {
                    return Err(MapError::overflow("prepared surface columns overflow"));
                }
                z_values.reserve(len);
                let mut prev: Option<i32> = None;
                for _ in 0..len {
                    let z = read_i32(&mut pos)?;
                    if let Some(p) = prev {
                        if z < p {
                            return Err(MapError::format("invalid prepared surface columns"));
                        }
                    }
                    prev = Some(z);
                    z_values.push(z);
                }
                let id = coords.len() as u32;
                if index.insert(pack_xy(x, y), id).is_some() {
                    return Err(MapError::format("invalid prepared surface columns"));
                }
                coords.push((x, y));
                ranges.push((start as u32, len as u32));
            }
            Ok(ColumnStore {
                index,
                coords,
                ranges,
                z_values,
            })
        };

        let occupied = read_columns()?;
        let inferred = read_columns()?;

        let block_count = read_count(&mut pos, 16)?;
        let mut blocks = fast_map_with_capacity(block_count);
        for _ in 0..block_count {
            let bx = read_i32(&mut pos)?;
            let by = read_i32(&mut pos)?;
            let level_count = read_count(&mut pos, 12)?;
            let mut levels: Vec<OccupiedLevel> = Vec::with_capacity(level_count);
            for _ in 0..level_count {
                let z = read_i32(&mut pos)?;
                let xy = read_u64(&mut pos)?;
                if let Some(last) = levels.last() {
                    if z <= last.z {
                        return Err(MapError::format("invalid prepared occupancy levels"));
                    }
                }
                levels.push(OccupiedLevel { z, xy });
            }
            if blocks.insert(pack_xy(bx, by), levels).is_some() {
                return Err(MapError::format("duplicate prepared occupancy block"));
            }
        }

        if pos != bytes.len() {
            return Err(MapError::format("unexpected trailing bytes in prepared surface"));
        }

        Ok(Self {
            occupied,
            inferred,
            blocks,
            observed_surfaces,
            inferred_surfaces,
            resolution,
            bounded_holes,
            filled_holes,
            free_rejected,
        })
    }

    /// Serialize a `lingtu.surface_map.v1` JSON preview response matching `GetSurfaceMapJson`.
    pub fn preview_json(
        &self,
        map_id: &str,
        source: &str,
        frame_id: &str,
        options: &LtMapSurfacePreviewOptions,
    ) -> MapResult<String> {
        if !options.headroom_m.is_finite()
            || options.headroom_m <= 0.0
            || !options.radius_m.is_finite()
            || options.radius_m < 0.0
            || !options.max_hole_area_m2.is_finite()
            || options.max_hole_area_m2 < 0.0
            || !options.max_slope.is_finite()
            || options.max_slope < 0.0
        {
            return Err(MapError::invalid_arg("invalid surface preview parameters"));
        }
        let max_points = if options.max_points == 0 {
            DEFAULT_PREVIEW_MAX_POINTS
        } else {
            options.max_points
        };
        let all_surfaces = self.surfaces(options.headroom_m)?;
        let observed: Vec<LtMapSurfaceCell> = all_surfaces
            .into_iter()
            .filter(|c| !self.inferred(c.x, c.y, c.z, c.z))
            .collect();
        let inferred = self.inferred_points();
        let resolution = self.resolution;
        let inferred_area = inferred.len() as f64 * resolution * resolution;
        let sampled = observed.len() > max_points || inferred.len() > max_points;

        let mut out = String::with_capacity(
            512 + (observed.len().min(max_points) + inferred.len().min(max_points)) * 24,
        );
        out.push_str("{\"success\":true,\"action\":\"get_surface_map\",\"schema\":\"lingtu.surface_map.v1\",\"map_id\":");
        json_escape_into(map_id, &mut out);
        let _ = write!(out, ",\"content_epoch\":{},\"source\":", options.content_epoch);
        json_escape_into(source, &mut out);
        out.push_str(",\"frame_id\":");
        json_escape_into(frame_id, &mut out);
        out.push_str(",\"resolution\":");
        format_f64_json(resolution, &mut out);
        out.push_str(",\"options\":{\"headroom_m\":");
        format_f64_json(options.headroom_m, &mut out);
        out.push_str(",\"radius_m\":");
        format_f64_json(options.radius_m, &mut out);
        out.push_str(",\"max_hole_area_m2\":");
        format_f64_json(options.max_hole_area_m2, &mut out);
        out.push_str(",\"max_slope\":");
        format_f64_json(options.max_slope, &mut out);
        let _ = write!(
            out,
            "}},\"observed_count\":{},\"inferred_count\":{},\"inferred_area_m2\":",
            observed.len(),
            inferred.len()
        );
        format_f64_json(inferred_area, &mut out);
        let _ = write!(
            out,
            ",\"sampled\":{},\"stats\":{{\"bounded_hole_slices\":{},\"filled_hole_slices\":{},\"free_rejected\":{}}}",
            if sampled { "true" } else { "false" },
            self.bounded_holes,
            self.filled_holes,
            self.free_rejected
        );

        let write_cells = |out: &mut String, key: &str, cells: &[LtMapSurfaceCell]| {
            out.push_str(",\"");
            out.push_str(key);
            out.push_str("\":[");
            let count = cells.len().min(max_points);
            for i in 0..count {
                if i > 0 {
                    out.push(',');
                }
                let c = cells[i * cells.len() / count];
                format_f64_json((c.x as f64 + 0.5) * resolution, out);
                out.push(',');
                format_f64_json((c.y as f64 + 0.5) * resolution, out);
                out.push(',');
                format_f64_json((c.z as f64 + 1.0) * resolution, out);
            }
            out.push(']');
        };
        write_cells(&mut out, "observed_xyz", &observed);
        write_cells(&mut out, "inferred_xyz", &inferred);
        out.push('}');
        Ok(out)
    }
}

