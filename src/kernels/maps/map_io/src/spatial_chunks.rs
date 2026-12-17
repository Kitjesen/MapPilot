#![forbid(unsafe_code)]

use crate::common::{fast_map_with_capacity, LtMapPointXyz};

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

#[inline]
fn tile_index(coord: f64, chunk_size_m: f32) -> i32 {
    (coord / (chunk_size_m as f64)).floor() as i32
}

struct ChunkBucket {
    min_xyz: [f64; 3],
    max_xyz: [f64; 3],
    finite_count: usize,
    tiles: crate::common::FastHashMap<(i32, i32), Vec<u8>>,
}

fn bucket_points_chunk(points: &[LtMapPointXyz], chunk_size_m: f32) -> ChunkBucket {
    let mut min_xyz = [f64::INFINITY; 3];
    let mut max_xyz = [f64::NEG_INFINITY; 3];
    let mut tile_ids: crate::common::FastHashMap<(i32, i32), usize> = fast_map_with_capacity(64);
    let mut entries: Vec<((i32, i32), Vec<u8>)> = Vec::with_capacity(64);
    let mut finite_count = 0usize;
    let mut last_key = (i32::MIN, i32::MIN);
    let mut last_idx = usize::MAX;

    for &pt in points {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
            continue;
        }
        let px = pt.x as f64;
        let py = pt.y as f64;
        let pz = pt.z as f64;
        min_xyz[0] = min_xyz[0].min(px);
        min_xyz[1] = min_xyz[1].min(py);
        min_xyz[2] = min_xyz[2].min(pz);
        max_xyz[0] = max_xyz[0].max(px);
        max_xyz[1] = max_xyz[1].max(py);
        max_xyz[2] = max_xyz[2].max(pz);
        let key = (tile_index(px, chunk_size_m), tile_index(py, chunk_size_m));
        let idx = if last_idx != usize::MAX && last_key == key {
            last_idx
        } else {
            let id = if let Some(&existing) = tile_ids.get(&key) {
                existing
            } else {
                let id = entries.len();
                tile_ids.insert(key, id);
                entries.push((key, Vec::with_capacity(1024 * 16)));
                id
            };
            last_key = key;
            last_idx = id;
            id
        };
        let buf = &mut entries[idx].1;
        buf.extend_from_slice(&pt.x.to_le_bytes());
        buf.extend_from_slice(&pt.y.to_le_bytes());
        buf.extend_from_slice(&pt.z.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        finite_count += 1;
    }

    let mut tiles = fast_map_with_capacity(entries.len());
    for (k, v) in entries {
        tiles.insert(k, v);
    }
    ChunkBucket {
        min_xyz,
        max_xyz,
        finite_count,
        tiles,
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
    let workers = if points.len() >= 524_288 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 4)
    } else {
        1
    };

    let mut buckets = if workers <= 1 {
        vec![bucket_points_chunk(points, chunk_size_m)]
    } else {
        let chunk_len = points.len().div_ceil(workers);
        std::thread::scope(|s| {
            let handles: Vec<_> = points
                .chunks(chunk_len)
                .map(|slice| s.spawn(move || bucket_points_chunk(slice, chunk_size_m)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut min_xyz = [f64::INFINITY; 3];
    let mut max_xyz = [f64::NEG_INFINITY; 3];
    let mut finite_count = 0usize;
    for b in &buckets {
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

    let mut keys: Vec<(i32, i32)> = if buckets.len() == 1 {
        buckets[0].tiles.keys().copied().collect()
    } else {
        let mut seen = fast_map_with_capacity::<(i32, i32), ()>(buckets[0].tiles.len() * 2);
        for b in &buckets {
            for &k in b.tiles.keys() {
                seen.insert(k, ());
            }
        }
        seen.into_keys().collect()
    };
    keys.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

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

    let mut tile_parts: Vec<((i32, i32), Vec<Vec<u8>>)> = Vec::with_capacity(keys.len());
    for key in keys {
        let mut total_bytes = 0usize;
        let mut parts = Vec::with_capacity(buckets.len());
        for b in &mut buckets {
            if let Some(v) = b.tiles.remove(&key) {
                total_bytes += v.len();
                parts.push(v);
            }
        }
        let point_count = (total_bytes / 16) as u32;
        manifest.extend_from_slice(&key.0.to_le_bytes());
        manifest.extend_from_slice(&key.1.to_le_bytes());
        manifest.extend_from_slice(&point_count.to_le_bytes());
        manifest.extend_from_slice(&0u32.to_le_bytes());
        tile_parts.push((key, parts));
    }

    let merge_tile = |(cx, cy): (i32, i32), mut parts: Vec<Vec<u8>>| -> SpatialChunkTile {
        let payload_bytes = if parts.len() == 1 {
            parts.pop().unwrap()
        } else {
            let total: usize = parts.iter().map(Vec::len).sum();
            let mut merged = Vec::with_capacity(total);
            for p in &parts {
                merged.extend_from_slice(p);
            }
            merged
        };
        SpatialChunkTile {
            cx,
            cy,
            point_count: (payload_bytes.len() / 16) as u32,
            payload_bytes,
        }
    };

    let tiles = if tile_parts.len() >= 4 && buckets.len() > 1 {
        let merge_workers = buckets.len().min(tile_parts.len());
        let chunk_len = tile_parts.len().div_ceil(merge_workers);
        let mut chunks: Vec<Vec<((i32, i32), Vec<Vec<u8>>)>> = Vec::with_capacity(merge_workers);
        while !tile_parts.is_empty() {
            let take = chunk_len.min(tile_parts.len());
            chunks.push(tile_parts.drain(..take).collect());
        }
        let groups: Vec<Vec<SpatialChunkTile>> = std::thread::scope(|s| {
            let handles: Vec<_> = chunks
                .into_iter()
                .map(|c| {
                    s.spawn(move || {
                        c.into_iter()
                            .map(|(k, parts)| merge_tile(k, parts))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut out = Vec::with_capacity(groups.iter().map(Vec::len).sum());
        for g in groups {
            out.extend(g);
        }
        out
    } else {
        tile_parts
            .into_iter()
            .map(|(k, parts)| merge_tile(k, parts))
            .collect()
    };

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
        let serial_bucket = bucket_points_chunk(&pts, chunk_size);
        let mut keys: Vec<(i32, i32)> = serial_bucket.tiles.keys().copied().collect();
        keys.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

        assert!(par.should_write);
        assert_eq!(par.finite_point_count, serial_bucket.finite_count);
        assert_eq!(par.tiles.len(), keys.len());

        let mut expected_manifest = Vec::with_capacity(72 + keys.len() * 16);
        expected_manifest.extend_from_slice(&MANIFEST_MAGIC);
        expected_manifest.extend_from_slice(&MANIFEST_VERSION.to_le_bytes());
        expected_manifest.extend_from_slice(&(keys.len() as u32).to_le_bytes());
        expected_manifest.extend_from_slice(&12345u64.to_le_bytes());
        expected_manifest.extend_from_slice(&67890i64.to_le_bytes());
        expected_manifest.extend_from_slice(&(serial_bucket.finite_count as u64).to_le_bytes());
        expected_manifest.extend_from_slice(&chunk_size.to_le_bytes());
        for a in 0..3 {
            expected_manifest.extend_from_slice(&(serial_bucket.min_xyz[a] as f32).to_le_bytes());
        }
        for a in 0..3 {
            expected_manifest.extend_from_slice(&(serial_bucket.max_xyz[a] as f32).to_le_bytes());
        }
        expected_manifest.extend_from_slice(&0u32.to_le_bytes());
        for (k, tile) in keys.iter().zip(par.tiles.iter()) {
            let expected_bytes = &serial_bucket.tiles[k];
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
