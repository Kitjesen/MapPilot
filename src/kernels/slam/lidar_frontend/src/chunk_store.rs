//! Spatial tile store for large saved point-cloud maps (`LTCHNK01` v1 binary format).
//!
//! Partitions a large point cloud into `<map_dir>/.chunks/manifest.bin` + `c_<cx>_<cy>.bin`
//! tiles and serves robot-centered radius queries through a thread-safe LRU tile cache.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::UNIX_EPOCH;

const MANIFEST_MAGIC: [u8; 8] = *b"LTCHNK01";
const MANIFEST_VERSION: u32 = 1;
const MANIFEST_HEADER_BYTES: usize = 72;
const MANIFEST_TILE_BYTES: usize = 16;
const CHUNK_POINT_BYTES: usize = 16;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamChunkPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamMapMetadata {
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
    pub point_count: u64,
    pub bounds_valid: u8,
    pub _pad: [u8; 7],
}

#[inline]
fn tile_index(coord: f64, chunk_size_m: f32) -> i32 {
    (coord / (chunk_size_m as f64)).floor() as i32
}

fn file_stamp(path: &Path) -> Option<(u64, i64)> {
    let meta = fs::metadata(path).ok()?;
    let size = meta.len();
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    };
    Some((size, mtime_ns))
}

fn atomic_write_bytes(final_path: &Path, write_fn: impl FnOnce(&mut BufWriter<File>) -> std::io::Result<()>) -> bool {
    let mut tmp_os = final_path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let tmp_path = PathBuf::from(tmp_os);
    let ok = File::create(&tmp_path)
        .and_then(|file| {
            let mut writer = BufWriter::new(file);
            write_fn(&mut writer)?;
            writer.flush()
        })
        .is_ok();
    if !ok {
        let _ = fs::remove_file(&tmp_path);
        return false;
    }
    if fs::rename(&tmp_path, final_path).is_ok() {
        return true;
    }
    // Windows rename fails if destination already exists; retry after removing old tile.
    let _ = fs::remove_file(final_path);
    if fs::rename(&tmp_path, final_path).is_ok() {
        return true;
    }
    let _ = fs::remove_file(&tmp_path);
    false
}

/// Compute finite point count and axis-aligned bounds over packed `xyzi` points.
pub fn compute_cloud_bounds(points: &[LtSlamChunkPoint]) -> LtSlamMapMetadata {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut finite_count = 0u64;

    for pt in points {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
            continue;
        }
        let x = pt.x as f64;
        let y = pt.y as f64;
        let z = pt.z as f64;
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        min_z = min_z.min(z);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
        max_z = max_z.max(z);
        finite_count += 1;
    }

    if finite_count == 0 {
        return LtSlamMapMetadata::default();
    }
    LtSlamMapMetadata {
        min_x,
        min_y,
        min_z,
        max_x,
        max_y,
        max_z,
        point_count: finite_count,
        bounds_valid: 1,
        _pad: [0; 7],
    }
}

struct LruEntry {
    points: Arc<Vec<LtSlamChunkPoint>>,
    last_used: u64,
}

#[derive(Default)]
struct TileLruCache {
    clock: u64,
    entries: HashMap<(i32, i32), LruEntry>,
}

impl TileLruCache {
    fn clear(&mut self) {
        self.clock = 0;
        self.entries.clear();
    }

    fn get(&mut self, key: (i32, i32)) -> Option<Arc<Vec<LtSlamChunkPoint>>> {
        let entry = self.entries.get_mut(&key)?;
        self.clock = self.clock.wrapping_add(1);
        entry.last_used = self.clock;
        Some(Arc::clone(&entry.points))
    }

    fn insert(
        &mut self,
        key: (i32, i32),
        points: Arc<Vec<LtSlamChunkPoint>>,
        max_cached_tiles: usize,
    ) -> Arc<Vec<LtSlamChunkPoint>> {
        if let Some(existing) = self.get(key) {
            return existing;
        }
        self.clock = self.clock.wrapping_add(1);
        let stamp = self.clock;
        self.entries.insert(
            key,
            LruEntry {
                points: Arc::clone(&points),
                last_used: stamp,
            },
        );
        while self.entries.len() > max_cached_tiles {
            if let Some((&victim, _)) = self.entries.iter().min_by_key(|(_, e)| e.last_used) {
                self.entries.remove(&victim);
            } else {
                break;
            }
        }
        points
    }
}

pub struct ChunkStore {
    open: bool,
    chunk_size_m: f32,
    max_cached_tiles: usize,
    chunks_dir: PathBuf,
    metadata: LtSlamMapMetadata,
    tile_counts: HashMap<(i32, i32), u32>,
    cache: Mutex<TileLruCache>,
}

impl ChunkStore {
    pub fn new(max_cached_tiles: usize) -> Self {
        Self {
            open: false,
            chunk_size_m: 20.0,
            max_cached_tiles: max_cached_tiles.max(4),
            chunks_dir: PathBuf::new(),
            metadata: LtSlamMapMetadata::default(),
            tile_counts: HashMap::new(),
            cache: Mutex::new(TileLruCache::default()),
        }
    }

    fn tile_path(&self, cx: i32, cy: i32) -> PathBuf {
        self.chunks_dir.join(format!("c_{cx}_{cy}.bin"))
    }

    fn clear_cache(&self) {
        if let Ok(mut guard) = self.cache.lock() {
            guard.clear();
        }
    }

    /// Warm-path manifest open. Returns `Ok(Some(meta))` when cached tiles match `pcd_path`,
    /// `Ok(None)` when the caller must load `pcd_path` and call `build_from_points`, and
    /// `Err("map_pcd_stat_failed")` when `pcd_path` cannot be stat'd.
    pub fn try_open_manifest(
        &mut self,
        pcd_path: &Path,
        chunk_size_m: f32,
        min_points_for_chunking: usize,
    ) -> Result<Option<LtSlamMapMetadata>, &'static str> {
        let clamped_size = chunk_size_m.clamp(5.0, 100.0);
        self.chunks_dir = pcd_path
            .parent()
            .unwrap_or_else(|| Path::new(""))
            .join(".chunks");
        self.open = false;
        self.tile_counts.clear();
        self.clear_cache();

        let (pcd_size, pcd_mtime_ns) = file_stamp(pcd_path).ok_or("map_pcd_stat_failed")?;
        let manifest_path = self.chunks_dir.join("manifest.bin");
        let Ok(file) = File::open(&manifest_path) else {
            return Ok(None);
        };
        let mut reader = BufReader::new(file);
        let mut hdr = [0u8; MANIFEST_HEADER_BYTES];
        if reader.read_exact(&mut hdr).is_err() {
            return Ok(None);
        }
        if hdr[0..8] != MANIFEST_MAGIC {
            return Ok(None);
        }
        let version = u32::from_le_bytes(hdr[8..12].try_into().unwrap());
        let tile_count = u32::from_le_bytes(hdr[12..16].try_into().unwrap());
        let stored_size = u64::from_le_bytes(hdr[16..24].try_into().unwrap());
        let stored_mtime = i64::from_le_bytes(hdr[24..32].try_into().unwrap());
        let total_points = u64::from_le_bytes(hdr[32..40].try_into().unwrap());
        let stored_chunk = f32::from_le_bytes(hdr[40..44].try_into().unwrap());
        let min_x = f32::from_le_bytes(hdr[44..48].try_into().unwrap());
        let min_y = f32::from_le_bytes(hdr[48..52].try_into().unwrap());
        let min_z = f32::from_le_bytes(hdr[52..56].try_into().unwrap());
        let max_x = f32::from_le_bytes(hdr[56..60].try_into().unwrap());
        let max_y = f32::from_le_bytes(hdr[60..64].try_into().unwrap());
        let max_z = f32::from_le_bytes(hdr[64..68].try_into().unwrap());

        if version != MANIFEST_VERSION
            || stored_size != pcd_size
            || stored_mtime != pcd_mtime_ns
            || (stored_chunk - clamped_size).abs() > 1.0e-4
            || tile_count == 0
            || total_points == 0
            || (total_points as usize) < min_points_for_chunking
        {
            return Ok(None);
        }

        let Some(tile_bytes_len) = (tile_count as usize).checked_mul(MANIFEST_TILE_BYTES) else {
            return Ok(None);
        };
        let mut tile_buf = vec![0u8; tile_bytes_len];
        if reader.read_exact(&mut tile_buf).is_err() {
            return Ok(None);
        }

        let mut counts = HashMap::with_capacity(tile_count as usize);
        for chunk in tile_buf.chunks_exact(MANIFEST_TILE_BYTES) {
            let cx = i32::from_le_bytes(chunk[0..4].try_into().unwrap());
            let cy = i32::from_le_bytes(chunk[4..8].try_into().unwrap());
            let point_count = u32::from_le_bytes(chunk[8..12].try_into().unwrap());
            if point_count > 0 {
                counts.insert((cx, cy), point_count);
            }
        }
        if counts.is_empty() {
            return Ok(None);
        }

        self.tile_counts = counts;
        self.chunk_size_m = stored_chunk;
        self.metadata = LtSlamMapMetadata {
            min_x: min_x as f64,
            min_y: min_y as f64,
            min_z: min_z as f64,
            max_x: max_x as f64,
            max_y: max_y as f64,
            max_z: max_z as f64,
            point_count: total_points,
            bounds_valid: 1,
            _pad: [0; 7],
        };
        self.open = true;
        Ok(Some(self.metadata))
    }

    /// Cold-path partition and atomic write. Returns `Ok((meta, chunked))`:
    /// `chunked == false` if the map is below `min_points_for_chunking` or the map directory
    /// is read-only (caller keeps `direct_cloud` in memory).
    pub fn build_from_points(
        &mut self,
        pcd_path: &Path,
        points: &[LtSlamChunkPoint],
        chunk_size_m: f32,
        min_points_for_chunking: usize,
    ) -> Result<(LtSlamMapMetadata, bool), &'static str> {
        let clamped_size = chunk_size_m.clamp(5.0, 100.0);
        self.chunks_dir = pcd_path
            .parent()
            .unwrap_or_else(|| Path::new(""))
            .join(".chunks");
        self.open = false;
        self.tile_counts.clear();
        self.clear_cache();

        let meta = compute_cloud_bounds(points);
        self.metadata = meta;
        if meta.point_count == 0 {
            return Err("map_pcd_empty");
        }
        if (meta.point_count as usize) < min_points_for_chunking {
            return Ok((meta, false));
        }

        let Some((pcd_size, pcd_mtime_ns)) = file_stamp(pcd_path) else {
            return Ok((meta, false));
        };
        if fs::create_dir_all(&self.chunks_dir).is_err() {
            return Ok((meta, false));
        }

        let mut buckets: HashMap<(i32, i32), Vec<LtSlamChunkPoint>> = HashMap::new();
        for &pt in points {
            if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
                continue;
            }
            let key = (
                tile_index(pt.x as f64, clamped_size),
                tile_index(pt.y as f64, clamped_size),
            );
            buckets.entry(key).or_default().push(pt);
        }
        if buckets.is_empty() {
            return Ok((meta, false));
        }

        let mut manifest_tiles: Vec<(i32, i32, u32)> = Vec::with_capacity(buckets.len());
        let mut counts: HashMap<(i32, i32), u32> = HashMap::with_capacity(buckets.len());

        for (&(cx, cy), pts) in &buckets {
            let final_path = self.tile_path(cx, cy);
            let wrote = atomic_write_bytes(&final_path, |writer| {
                for pt in pts {
                    writer.write_all(&pt.x.to_le_bytes())?;
                    writer.write_all(&pt.y.to_le_bytes())?;
                    writer.write_all(&pt.z.to_le_bytes())?;
                    writer.write_all(&pt.intensity.to_le_bytes())?;
                }
                Ok(())
            });
            if !wrote {
                return Ok((meta, false));
            }
            let count = pts.len() as u32;
            counts.insert((cx, cy), count);
            manifest_tiles.push((cx, cy, count));
        }

        let manifest_path = self.chunks_dir.join("manifest.bin");
        let wrote_manifest = atomic_write_bytes(&manifest_path, |writer| {
            writer.write_all(&MANIFEST_MAGIC)?;
            writer.write_all(&MANIFEST_VERSION.to_le_bytes())?;
            writer.write_all(&(manifest_tiles.len() as u32).to_le_bytes())?;
            writer.write_all(&pcd_size.to_le_bytes())?;
            writer.write_all(&pcd_mtime_ns.to_le_bytes())?;
            writer.write_all(&meta.point_count.to_le_bytes())?;
            writer.write_all(&clamped_size.to_le_bytes())?;
            writer.write_all(&(meta.min_x as f32).to_le_bytes())?;
            writer.write_all(&(meta.min_y as f32).to_le_bytes())?;
            writer.write_all(&(meta.min_z as f32).to_le_bytes())?;
            writer.write_all(&(meta.max_x as f32).to_le_bytes())?;
            writer.write_all(&(meta.max_y as f32).to_le_bytes())?;
            writer.write_all(&(meta.max_z as f32).to_le_bytes())?;
            writer.write_all(&0u32.to_le_bytes())?;
            for &(cx, cy, count) in &manifest_tiles {
                writer.write_all(&cx.to_le_bytes())?;
                writer.write_all(&cy.to_le_bytes())?;
                writer.write_all(&count.to_le_bytes())?;
                writer.write_all(&0u32.to_le_bytes())?;
            }
            Ok(())
        });
        if !wrote_manifest {
            return Ok((meta, false));
        }

        self.tile_counts = counts;
        self.chunk_size_m = clamped_size;
        self.open = true;
        Ok((meta, true))
    }

    fn load_tile_cached(&self, key: (i32, i32)) -> Option<Arc<Vec<LtSlamChunkPoint>>> {
        if let Ok(mut guard) = self.cache.lock() {
            if let Some(hit) = guard.get(key) {
                return Some(hit);
            }
        }
        let count = *self.tile_counts.get(&key)? as usize;
        if count == 0 {
            return None;
        }
        let byte_len = count.checked_mul(CHUNK_POINT_BYTES)?;
        let mut raw = vec![0u8; byte_len];
        let mut file = File::open(self.tile_path(key.0, key.1)).ok()?;
        file.read_exact(&mut raw).ok()?;

        let mut points = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(CHUNK_POINT_BYTES) {
            points.push(LtSlamChunkPoint {
                x: f32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                y: f32::from_le_bytes(chunk[4..8].try_into().unwrap()),
                z: f32::from_le_bytes(chunk[8..12].try_into().unwrap()),
                intensity: f32::from_le_bytes(chunk[12..16].try_into().unwrap()),
            });
        }
        let arc = Arc::new(points);
        if let Ok(mut guard) = self.cache.lock() {
            return Some(guard.insert(key, arc, self.max_cached_tiles));
        }
        Some(arc)
    }

    fn matching_tile_keys(&self, center_x: f64, center_y: f64, radius_m: f64) -> (Vec<(i32, i32)>, usize) {
        if !self.open || !center_x.is_finite() || !center_y.is_finite() {
            return (Vec::new(), 0);
        }
        let effective_radius = radius_m.max(5.0);
        let min_cx = tile_index(center_x - effective_radius, self.chunk_size_m);
        let max_cx = tile_index(center_x + effective_radius, self.chunk_size_m);
        let min_cy = tile_index(center_y - effective_radius, self.chunk_size_m);
        let max_cy = tile_index(center_y + effective_radius, self.chunk_size_m);

        let mut keys = Vec::new();
        let mut estimated = 0usize;
        for cx in min_cx..=max_cx {
            for cy in min_cy..=max_cy {
                if let Some(&count) = self.tile_counts.get(&(cx, cy)) {
                    keys.push((cx, cy));
                    estimated += count as usize;
                }
            }
        }
        (keys, estimated)
    }

    pub fn estimate_radius_points(&self, center_x: f64, center_y: f64, radius_m: f64) -> usize {
        self.matching_tile_keys(center_x, center_y, radius_m).1
    }

    pub fn load_radius(
        &self,
        center_x: f64,
        center_y: f64,
        radius_m: f64,
        out: &mut [LtSlamChunkPoint],
    ) -> Result<usize, usize> {
        let (keys, _) = self.matching_tile_keys(center_x, center_y, radius_m);
        if keys.is_empty() {
            return Ok(0);
        }
        let padded_radius = radius_m.max(5.0) + 2.0;
        let padded_radius_sq = padded_radius * padded_radius;

        let mut written = 0usize;
        let mut overflow = false;
        for key in keys {
            let Some(tile) = self.load_tile_cached(key) else {
                continue;
            };
            for &pt in tile.iter() {
                let dx = (pt.x as f64) - center_x;
                let dy = (pt.y as f64) - center_y;
                if dx * dx + dy * dy > padded_radius_sq {
                    continue;
                }
                if written < out.len() {
                    out[written] = pt;
                } else {
                    overflow = true;
                }
                written += 1;
            }
        }
        if overflow {
            Err(written)
        } else {
            Ok(written)
        }
    }

    pub fn nearest_tile_center(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        if !self.open || self.tile_counts.is_empty() || !x.is_finite() || !y.is_finite() {
            return None;
        }
        let size = self.chunk_size_m as f64;
        let half = 0.5 * size;
        let mut best_d2 = f64::INFINITY;
        let mut best = (0.0, 0.0);
        for &(cx, cy) in self.tile_counts.keys() {
            let tx = (cx as f64) * size + half;
            let ty = (cy as f64) * size + half;
            let dx = tx - x;
            let dy = ty - y;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best = (tx, ty);
            }
        }
        Some(best)
    }

    #[inline]
    pub fn is_open(&self) -> bool {
        self.open
    }

    #[inline]
    pub fn chunk_size_m(&self) -> f32 {
        self.chunk_size_m
    }

    #[inline]
    pub fn total_tile_count(&self) -> usize {
        self.tile_counts.len()
    }

    #[inline]
    pub fn cached_tile_count(&self) -> usize {
        self.cache.lock().map_or(0, |g| g.entries.len())
    }

    #[inline]
    pub fn metadata(&self) -> LtSlamMapMetadata {
        self.metadata
    }
}
