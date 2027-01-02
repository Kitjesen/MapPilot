#![forbid(unsafe_code)]

use crate::common::{fast_floor_i64, fast_map_with_capacity, LtMapPointXyz};

pub const MANIFEST_MAGIC: [u8; 8] = *b"LTCHNK01";
pub const MANIFEST_VERSION: u32 = 1;
pub const DEFAULT_CHUNK_SIZE_M: f32 = 20.0;
pub const DEFAULT_MIN_POINTS_FOR_CHUNKING: usize = 120_000;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapChunkTileMeta {
    pub cx: i32,
    pub cy: i32,
    pub point_count: u32,
    pub byte_len: usize,
}

#[derive(Clone, Debug)]
pub struct SpatialChunkTile {
    pub cx: i32,
    pub cy: i32,
    pub point_count: u32,
    pub payload_bytes: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct SpatialChunkPlan {
    pub finite_point_count: usize,
    pub should_write: bool,
    pub chunk_size_m: f32,
    pub tiles: Vec<SpatialChunkTile>,
    pub manifest_bytes: Vec<u8>,
}

#[inline]
pub fn clamp_chunk_size(chunk_size_m: f32) -> f32 {
    if chunk_size_m.is_finite() {
        chunk_size_m.clamp(5.0, 100.0)
    } else {
        DEFAULT_CHUNK_SIZE_M
    }
}

#[inline(always)]
fn tile_index_fast(coord: f64, cs: f64, inv_cs: f64) -> i32 {
    if coord.abs() < 1.0e12 {
        let mut q = fast_floor_i64(coord * inv_cs);
        if (q as f64) * cs > coord {
            q -= 1;
        } else if ((q + 1) as f64) * cs <= coord {
            q += 1;
        }
        q as i32
    } else {
        (coord / cs).floor() as i32
    }
}

struct ChunkCounts {
    min_xyz: [f64; 3],
    max_xyz: [f64; 3],
    finite_count: usize,
    counts: crate::common::FastHashMap<(i32, i32), usize>,
}

/// Pass 1: count points per tile + track global AABB with zero payload writes.
/// Caches the active tile's `[x0, x1) x [y0, y1)` world bounds so scanline-coherent
/// runs skip both `tile_index_fast` and hash lookups completely.
fn count_points_chunk(points: &[LtMapPointXyz], chunk_size_m: f32) -> ChunkCounts {
    let cs = chunk_size_m as f64;
    let inv_cs = 1.0 / cs;
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut min_z = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut max_z = f32::NEG_INFINITY;
    let mut tile_ids: crate::common::FastHashMap<(i32, i32), usize> = fast_map_with_capacity(64);
    let mut entries: Vec<((i32, i32), usize)> = Vec::with_capacity(64);
    const CACHE_MASK: usize = 255;
    let mut cache = [(i32::MIN, i32::MIN, u32::MAX); CACHE_MASK + 1];
    let mut finite_count = 0usize;
    let mut cur_idx = usize::MAX;
    let mut cur_x0 = 0.0_f64;
    let mut cur_x1 = -1.0_f64;
    let mut cur_y0 = 0.0_f64;
    let mut cur_y1 = -1.0_f64;

    for &pt in points {
        if !(pt.x.is_finite() & pt.y.is_finite() & pt.z.is_finite()) {
            continue;
        }
        if pt.x < min_x { min_x = pt.x; }
        if pt.y < min_y { min_y = pt.y; }
        if pt.z < min_z { min_z = pt.z; }
        if pt.x > max_x { max_x = pt.x; }
        if pt.y > max_y { max_y = pt.y; }
        if pt.z > max_z { max_z = pt.z; }
        let px = pt.x as f64;
        let py = pt.y as f64;
        if !(px >= cur_x0 && px < cur_x1 && py >= cur_y0 && py < cur_y1) {
            let cx = tile_index_fast(px, cs, inv_cs);
            let cy = tile_index_fast(py, cs, inv_cs);
            let slot = ((cx as usize).wrapping_mul(31) ^ (cy as usize)) & CACHE_MASK;
            let c = cache[slot];
            cur_idx = if c.2 != u32::MAX && c.0 == cx && c.1 == cy {
                c.2 as usize
            } else {
                let key = (cx, cy);
                let id = if let Some(&existing) = tile_ids.get(&key) {
                    existing
                } else {
                    let id = entries.len();
                    tile_ids.insert(key, id);
                    entries.push((key, 0));
                    id
                };
                cache[slot] = (cx, cy, id as u32);
                id
            };
            cur_x0 = (cx as f64) * cs;
            cur_x1 = ((cx + 1) as f64) * cs;
            cur_y0 = (cy as f64) * cs;
            cur_y1 = ((cy + 1) as f64) * cs;
        }
        entries[cur_idx].1 += 1;
        finite_count += 1;
    }

    let mut counts = fast_map_with_capacity(entries.len());
    for (k, v) in entries {
        counts.insert(k, v);
    }
    ChunkCounts {
        min_xyz: [min_x as f64, min_y as f64, min_z as f64],
        max_xyz: [max_x as f64, max_y as f64, max_z as f64],
        finite_count,
        counts,
    }
}

/// Pass 2: pack points directly into pre-sized final tile output slices (zero reallocations,
/// zero merge copies, byte-for-byte identical point order to serial bucketing).
fn scatter_points_chunk(
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    key_to_tile: &crate::common::FastHashMap<(i32, i32), usize>,
    dst_slices: &mut [&mut [u8]],
) {
    let cs = chunk_size_m as f64;
    let inv_cs = 1.0 / cs;
    let mut cursors = vec![0usize; dst_slices.len()];
    const CACHE_MASK: usize = 255;
    let mut cache = [(i32::MIN, i32::MIN, u32::MAX); CACHE_MASK + 1];
    let mut cur_tile = usize::MAX;
    let mut cur_x0 = 0.0_f64;
    let mut cur_x1 = -1.0_f64;
    let mut cur_y0 = 0.0_f64;
    let mut cur_y1 = -1.0_f64;

    for &pt in points {
        if !(pt.x.is_finite() & pt.y.is_finite() & pt.z.is_finite()) {
            continue;
        }
        let px = pt.x as f64;
        let py = pt.y as f64;
        if !(px >= cur_x0 && px < cur_x1 && py >= cur_y0 && py < cur_y1) {
            let cx = tile_index_fast(px, cs, inv_cs);
            let cy = tile_index_fast(py, cs, inv_cs);
            let slot = ((cx as usize).wrapping_mul(31) ^ (cy as usize)) & CACHE_MASK;
            let c = cache[slot];
            cur_tile = if c.2 != u32::MAX && c.0 == cx && c.1 == cy {
                c.2 as usize
            } else {
                let id = key_to_tile[&(cx, cy)];
                cache[slot] = (cx, cy, id as u32);
                id
            };
            cur_x0 = (cx as f64) * cs;
            cur_x1 = ((cx + 1) as f64) * cs;
            cur_y0 = (cy as f64) * cs;
            cur_y1 = ((cy + 1) as f64) * cs;
        }
        let pos = cursors[cur_tile];
        cursors[cur_tile] = pos + 16;
        let dst = &mut dst_slices[cur_tile][pos..pos + 16];
        dst[0..4].copy_from_slice(&pt.x.to_le_bytes());
        dst[4..8].copy_from_slice(&pt.y.to_le_bytes());
        dst[8..12].copy_from_slice(&pt.z.to_le_bytes());
        dst[12..16].copy_from_slice(&[0, 0, 0, 0]);
    }
}

/// Serial Pass 2: appends directly into `Vec::with_capacity(count * 16)` tiles (avoiding
/// redundant pre-zeroing of multi-MB payloads) with a 64-point stack batch buffer for coherent runs.
fn scatter_points_serial(
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    key_to_tile: &crate::common::FastHashMap<(i32, i32), usize>,
    tiles: &mut [SpatialChunkTile],
) {
    let cs = chunk_size_m as f64;
    let inv_cs = 1.0 / cs;
    const CACHE_MASK: usize = 255;
    let mut cache = [(i32::MIN, i32::MIN, u32::MAX); CACHE_MASK + 1];
    let mut cur_tile = usize::MAX;
    let mut cur_x0 = 0.0_f64;
    let mut cur_x1 = -1.0_f64;
    let mut cur_y0 = 0.0_f64;
    let mut cur_y1 = -1.0_f64;
    let mut batch = [0u8; 64 * 16];
    let mut blen = 0usize;

    for &pt in points {
        if !(pt.x.is_finite() & pt.y.is_finite() & pt.z.is_finite()) {
            continue;
        }
        let px = pt.x as f64;
        let py = pt.y as f64;
        if !(px >= cur_x0 && px < cur_x1 && py >= cur_y0 && py < cur_y1) {
            if blen > 0 {
                tiles[cur_tile].payload_bytes.extend_from_slice(&batch[..blen]);
                blen = 0;
            }
            let cx = tile_index_fast(px, cs, inv_cs);
            let cy = tile_index_fast(py, cs, inv_cs);
            let slot = ((cx as usize).wrapping_mul(31) ^ (cy as usize)) & CACHE_MASK;
            let c = cache[slot];
            cur_tile = if c.2 != u32::MAX && c.0 == cx && c.1 == cy {
                c.2 as usize
            } else {
                let id = key_to_tile[&(cx, cy)];
                cache[slot] = (cx, cy, id as u32);
                id
            };
            cur_x0 = (cx as f64) * cs;
            cur_x1 = ((cx + 1) as f64) * cs;
            cur_y0 = (cy as f64) * cs;
            cur_y1 = ((cy + 1) as f64) * cs;
        }
        batch[blen..blen + 4].copy_from_slice(&pt.x.to_le_bytes());
        batch[blen + 4..blen + 8].copy_from_slice(&pt.y.to_le_bytes());
        batch[blen + 8..blen + 12].copy_from_slice(&pt.z.to_le_bytes());
        batch[blen + 12..blen + 16].copy_from_slice(&[0, 0, 0, 0]);
        blen += 16;
        if blen == batch.len() {
            tiles[cur_tile].payload_bytes.extend_from_slice(&batch);
            blen = 0;
        }
    }
    if blen > 0 {
        tiles[cur_tile].payload_bytes.extend_from_slice(&batch[..blen]);
    }
}

pub fn build_spatial_chunk_plan(
    points: &[LtMapPointXyz],
    chunk_size_m_raw: f32,
    min_points_for_chunking: usize,
    pcd_size_bytes: u64,
    pcd_mtime_ns: i64,
) -> SpatialChunkPlan {
    let chunk_size_m = clamp_chunk_size(chunk_size_m_raw);
    let workers = if points.len() >= 500_000 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 6)
    } else {
        1
    };

    let chunk_len = if workers <= 1 {
        points.len().max(1)
    } else {
        points.len().div_ceil(workers)
    };
    let point_chunks: Vec<&[LtMapPointXyz]> = if points.is_empty() {
        vec![points]
    } else {
        points.chunks(chunk_len).collect()
    };

    let part_counts: Vec<ChunkCounts> = if point_chunks.len() <= 1 {
        vec![count_points_chunk(points, chunk_size_m)]
    } else {
        std::thread::scope(|s| {
            let handles: Vec<_> = point_chunks
                .iter()
                .map(|&slice| s.spawn(move || count_points_chunk(slice, chunk_size_m)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut min_xyz = [f64::INFINITY; 3];
    let mut max_xyz = [f64::NEG_INFINITY; 3];
    let mut finite_count = 0usize;
    for b in &part_counts {
        for a in 0..3 {
            min_xyz[a] = min_xyz[a].min(b.min_xyz[a]);
            max_xyz[a] = max_xyz[a].max(b.max_xyz[a]);
        }
        finite_count += b.finite_count;
    }

    if finite_count == 0 || finite_count < min_points_for_chunking {
        return SpatialChunkPlan {
            finite_point_count: finite_count,
            should_write: false,
            chunk_size_m,
            tiles: Vec::new(),
            manifest_bytes: Vec::new(),
        };
    }

    let mut total_by_key: crate::common::FastHashMap<(i32, i32), usize> =
        fast_map_with_capacity(part_counts[0].counts.len() * 2 + 16);
    for b in &part_counts {
        for (&k, &cnt) in &b.counts {
            *total_by_key.entry(k).or_insert(0) += cnt;
        }
    }
    let mut keys: Vec<(i32, i32)> = total_by_key.keys().copied().collect();
    keys.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

    let mut key_to_tile: crate::common::FastHashMap<(i32, i32), usize> =
        fast_map_with_capacity(keys.len());
    for (ti, &k) in keys.iter().enumerate() {
        key_to_tile.insert(k, ti);
    }

    // 72-byte little-endian ManifestHeader matching LTCHNK01 v1.
    let mut manifest = Vec::with_capacity(72 + keys.len() * 16);
    manifest.extend_from_slice(&MANIFEST_MAGIC);
    manifest.extend_from_slice(&MANIFEST_VERSION.to_le_bytes());
    manifest.extend_from_slice(&(keys.len() as u32).to_le_bytes());
    manifest.extend_from_slice(&pcd_size_bytes.to_le_bytes());
    manifest.extend_from_slice(&pcd_mtime_ns.to_le_bytes());
    manifest.extend_from_slice(&(finite_count as u64).to_le_bytes());
    manifest.extend_from_slice(&chunk_size_m.to_le_bytes());
    manifest.extend_from_slice(&(min_xyz[0] as f32).to_le_bytes());
    manifest.extend_from_slice(&(min_xyz[1] as f32).to_le_bytes());
    manifest.extend_from_slice(&(min_xyz[2] as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_xyz[0] as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_xyz[1] as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_xyz[2] as f32).to_le_bytes());
    manifest.extend_from_slice(&0u32.to_le_bytes());

    let parallel = point_chunks.len() > 1;
    let mut tiles: Vec<SpatialChunkTile> = Vec::with_capacity(keys.len());
    for &key in &keys {
        let count = total_by_key[&key];
        let pc = count as u32;
        manifest.extend_from_slice(&key.0.to_le_bytes());
        manifest.extend_from_slice(&key.1.to_le_bytes());
        manifest.extend_from_slice(&pc.to_le_bytes());
        manifest.extend_from_slice(&0u32.to_le_bytes());
        tiles.push(SpatialChunkTile {
            cx: key.0,
            cy: key.1,
            point_count: pc,
            payload_bytes: if parallel {
                vec![0u8; count * 16]
            } else {
                Vec::with_capacity(count * 16)
            },
        });
    }

    if !parallel {
        scatter_points_serial(points, chunk_size_m, &key_to_tile, &mut tiles);
    } else {
        // Split each tile's final payload into disjoint worker subslices matching Pass 1 counts.
        let n_workers = point_chunks.len();
        let n_tiles = tiles.len();
        let mut worker_slices: Vec<Vec<&mut [u8]>> =
            (0..n_workers).map(|_| Vec::with_capacity(n_tiles)).collect();
        for (ti, tile) in tiles.iter_mut().enumerate() {
            let key = keys[ti];
            let mut rest = tile.payload_bytes.as_mut_slice();
            for (wi, pc) in part_counts.iter().enumerate() {
                let bytes = pc.counts.get(&key).copied().unwrap_or(0) * 16;
                let (head, tail) = rest.split_at_mut(bytes);
                worker_slices[wi].push(head);
                rest = tail;
            }
        }
        let k2t_ref = &key_to_tile;
        std::thread::scope(|s| {
            for (&pt_slice, mut dst) in point_chunks.iter().zip(worker_slices.into_iter()) {
                s.spawn(move || {
                    scatter_points_chunk(pt_slice, chunk_size_m, k2t_ref, &mut dst);
                });
            }
        });
    }

    SpatialChunkPlan {
        finite_point_count: finite_count,
        should_write: true,
        chunk_size_m,
        tiles,
        manifest_bytes: manifest,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn serial_bucket_reference(
        points: &[LtMapPointXyz],
        chunk_size_m: f32,
    ) -> ([f64; 3], [f64; 3], usize, crate::common::FastHashMap<(i32, i32), Vec<u8>>) {
        let mut min_xyz = [f64::INFINITY; 3];
        let mut max_xyz = [f64::NEG_INFINITY; 3];
        let mut finite_count = 0usize;
        let mut tiles: crate::common::FastHashMap<(i32, i32), Vec<u8>> = fast_map_with_capacity(64);
        for &pt in points {
            if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
                continue;
            }
            let (px, py, pz) = (pt.x as f64, pt.y as f64, pt.z as f64);
            min_xyz[0] = min_xyz[0].min(px);
            min_xyz[1] = min_xyz[1].min(py);
            min_xyz[2] = min_xyz[2].min(pz);
            max_xyz[0] = max_xyz[0].max(px);
            max_xyz[1] = max_xyz[1].max(py);
            max_xyz[2] = max_xyz[2].max(pz);
            let key = (
                (px / chunk_size_m as f64).floor() as i32,
                (py / chunk_size_m as f64).floor() as i32,
            );
            let buf = tiles.entry(key).or_default();
            buf.extend_from_slice(&pt.x.to_le_bytes());
            buf.extend_from_slice(&pt.y.to_le_bytes());
            buf.extend_from_slice(&pt.z.to_le_bytes());
            buf.extend_from_slice(&0u32.to_le_bytes());
            finite_count += 1;
        }
        (min_xyz, max_xyz, finite_count, tiles)
    }

    // Verify parallel direct-pack chunking matches serial bucketing byte-for-byte.
    #[test]
    fn parallel_chunk_plan_matches_serial() {
        let mut pts = Vec::with_capacity(530_000);
        for i in 0..530_000usize {
            if i % 997 == 0 {
                pts.push(LtMapPointXyz {
                    x: f32::NAN,
                    y: 0.0,
                    z: 0.0,
                });
                continue;
            }
            let x = ((i % 7) as f32) * 12.5 - 25.0;
            let y = (((i / 7) % 5) as f32) * 13.0 - 20.0;
            let z = (i % 100) as f32 * 0.1;
            pts.push(LtMapPointXyz { x, y, z });
        }
        let chunk_size = 20.0_f32;
        let par = build_spatial_chunk_plan(&pts, chunk_size, 100, 12345, 67890);
        let (min_xyz, max_xyz, finite_count, ref_tiles) = serial_bucket_reference(&pts, chunk_size);
        let mut keys: Vec<(i32, i32)> = ref_tiles.keys().copied().collect();
        keys.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

        assert!(par.should_write);
        assert_eq!(par.finite_point_count, finite_count);
        assert_eq!(par.tiles.len(), keys.len());

        let mut expected_manifest = Vec::with_capacity(72 + keys.len() * 16);
        expected_manifest.extend_from_slice(&MANIFEST_MAGIC);
        expected_manifest.extend_from_slice(&MANIFEST_VERSION.to_le_bytes());
        expected_manifest.extend_from_slice(&(keys.len() as u32).to_le_bytes());
        expected_manifest.extend_from_slice(&12345u64.to_le_bytes());
        expected_manifest.extend_from_slice(&67890i64.to_le_bytes());
        expected_manifest.extend_from_slice(&(finite_count as u64).to_le_bytes());
        expected_manifest.extend_from_slice(&chunk_size.to_le_bytes());
        for a in 0..3 {
            expected_manifest.extend_from_slice(&(min_xyz[a] as f32).to_le_bytes());
        }
        for a in 0..3 {
            expected_manifest.extend_from_slice(&(max_xyz[a] as f32).to_le_bytes());
        }
        expected_manifest.extend_from_slice(&0u32.to_le_bytes());
        for (k, tile) in keys.iter().zip(par.tiles.iter()) {
            let expected_bytes = &ref_tiles[k];
            let pc = (expected_bytes.len() / 16) as u32;
            expected_manifest.extend_from_slice(&k.0.to_le_bytes());
            expected_manifest.extend_from_slice(&k.1.to_le_bytes());
            expected_manifest.extend_from_slice(&pc.to_le_bytes());
            expected_manifest.extend_from_slice(&0u32.to_le_bytes());
            assert_eq!((tile.cx, tile.cy), *k);
            assert_eq!(tile.point_count, pc);
            assert_eq!(&tile.payload_bytes, expected_bytes);
        }
        assert_eq!(par.manifest_bytes, expected_manifest);
    }
}
