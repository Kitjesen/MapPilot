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

pub fn build_spatial_chunk_plan(
    points: &[LtMapPointXyz],
    chunk_size_m_raw: f32,
    min_points_for_chunking: usize,
    pcd_size_bytes: u64,
    pcd_mtime_ns: i64,
) -> SpatialChunkPlan {
    let chunk_size_m = clamp_chunk_size(chunk_size_m_raw);
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;

    let mut tile_ids: crate::common::FastHashMap<(i32, i32), usize> = fast_map_with_capacity(64);
    let mut tile_entries: Vec<((i32, i32), Vec<LtMapPointXyz>)> = Vec::with_capacity(64);
    let mut finite_count = 0usize;
    let mut last_key: (i32, i32) = (i32::MIN, i32::MIN);
    let mut last_idx: usize = usize::MAX;

    for &pt in points {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
            continue;
        }
        let px = pt.x as f64;
        let py = pt.y as f64;
        let pz = pt.z as f64;
        min_x = min_x.min(px);
        min_y = min_y.min(py);
        min_z = min_z.min(pz);
        max_x = max_x.max(px);
        max_y = max_y.max(py);
        max_z = max_z.max(pz);
        let key = (tile_index(px, chunk_size_m), tile_index(py, chunk_size_m));
        if last_idx != usize::MAX && last_key == key {
            tile_entries[last_idx].1.push(pt);
        } else {
            let idx = if let Some(&existing) = tile_ids.get(&key) {
                existing
            } else {
                let id = tile_entries.len();
                tile_ids.insert(key, id);
                tile_entries.push((key, Vec::with_capacity(1024)));
                id
            };
            last_key = key;
            last_idx = idx;
            tile_entries[idx].1.push(pt);
        }
        finite_count += 1;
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

    let mut entries = tile_entries;
    entries.sort_unstable_by(|a, b| a.0 .0.cmp(&b.0 .0).then_with(|| a.0 .1.cmp(&b.0 .1)));

    let mut manifest = Vec::with_capacity(72 + entries.len() * 16);

    // 72-byte little-endian ManifestHeader matching LTCHNK01 v1.
    manifest.extend_from_slice(&MANIFEST_MAGIC);
    manifest.extend_from_slice(&MANIFEST_VERSION.to_le_bytes());
    manifest.extend_from_slice(&(entries.len() as u32).to_le_bytes());
    manifest.extend_from_slice(&pcd_size_bytes.to_le_bytes());
    manifest.extend_from_slice(&pcd_mtime_ns.to_le_bytes());
    manifest.extend_from_slice(&(finite_count as u64).to_le_bytes());
    manifest.extend_from_slice(&chunk_size_m.to_le_bytes());
    manifest.extend_from_slice(&(min_x as f32).to_le_bytes());
    manifest.extend_from_slice(&(min_y as f32).to_le_bytes());
    manifest.extend_from_slice(&(min_z as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_x as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_y as f32).to_le_bytes());
    manifest.extend_from_slice(&(max_z as f32).to_le_bytes());
    manifest.extend_from_slice(&0u32.to_le_bytes());

    for ((cx, cy), pts) in &entries {
        let point_count = pts.len() as u32;
        manifest.extend_from_slice(&cx.to_le_bytes());
        manifest.extend_from_slice(&cy.to_le_bytes());
        manifest.extend_from_slice(&point_count.to_le_bytes());
        manifest.extend_from_slice(&0u32.to_le_bytes());
    }

    fn pack_tile((cx, cy): (i32, i32), pts: &[LtMapPointXyz]) -> SpatialChunkTile {
        let point_count = pts.len() as u32;
        let mut payload = Vec::with_capacity(pts.len() * 16);
        for pt in pts {
            payload.extend_from_slice(&pt.x.to_le_bytes());
            payload.extend_from_slice(&pt.y.to_le_bytes());
            payload.extend_from_slice(&pt.z.to_le_bytes());
            payload.extend_from_slice(&0u32.to_le_bytes());
        }
        SpatialChunkTile {
            cx,
            cy,
            point_count,
            payload_bytes: payload,
        }
    }

    // Parallelize tile byte packing only on multi-million-point maps where thread spawn amortizes.
    let workers = if entries.len() >= 4 && finite_count >= 2_000_000 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 4)
            .min(entries.len())
    } else {
        1
    };

    let tiles: Vec<SpatialChunkTile> = if workers <= 1 {
        entries
            .into_iter()
            .map(|(key, pts)| pack_tile(key, &pts))
            .collect()
    } else {
        let chunk_len = entries.len().div_ceil(workers);
        let groups: Vec<Vec<SpatialChunkTile>> = std::thread::scope(|s| {
            let handles: Vec<_> = entries
                .chunks(chunk_len)
                .map(|slice| {
                    s.spawn(move || {
                        slice
                            .iter()
                            .map(|(key, pts)| pack_tile(*key, pts))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut out = Vec::with_capacity(entries.len());
        for group in groups {
            out.extend(group);
        }
        out
    };

    SpatialChunkPlan {
        finite_point_count: finite_count,
        should_write: true,
        chunk_size_m,
        tiles,
        manifest_bytes: manifest,
    }
}
