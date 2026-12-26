#![forbid(unsafe_code)]

//! Pure-Rust spatial chunk store ported from `src/localization/slam/cpp/map_chunks.{hpp,cpp}`.
//!
//! Zero-PCL implementation delegating `LTCHNK01` v1 partitioning and manifest
//! serialization to `lingtu_map_core_rs::spatial_chunks`, PCD loading to
//! `lingtu_map_core_rs::pcd`, and LRU tile streaming to `lingtu_slam_core::ChunkStore`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::UNIX_EPOCH;

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::load_pcd_file;
use lingtu_map_core_rs::spatial_chunks::{
    build_spatial_chunk_plan, clamp_chunk_size, DEFAULT_CHUNK_SIZE_M,
    DEFAULT_MIN_POINTS_FOR_CHUNKING,
};
use lingtu_slam_core::chunk_store::{ChunkStore, LtSlamChunkPoint, LtSlamMapMetadata};

use crate::types::LoadedMapMetadata;

static CHUNK_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ChunkPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

impl From<LtSlamChunkPoint> for ChunkPoint {
    fn from(pt: LtSlamChunkPoint) -> Self {
        Self {
            x: pt.x,
            y: pt.y,
            z: pt.z,
            intensity: pt.intensity,
        }
    }
}

impl From<ChunkPoint> for LtSlamChunkPoint {
    fn from(pt: ChunkPoint) -> Self {
        Self {
            x: pt.x,
            y: pt.y,
            z: pt.z,
            intensity: pt.intensity,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ChunkOpenResult {
    pub ok: bool,
    pub chunked: bool,
    pub built_fresh: bool,
    pub error: String,
    pub metadata: LoadedMapMetadata,
    /// Populated only when `chunked == false` (small map kept directly in memory).
    pub direct_cloud: Vec<ChunkPoint>,
}

fn from_lt_metadata(meta: LtSlamMapMetadata) -> LoadedMapMetadata {
    LoadedMapMetadata {
        bounds_valid: meta.bounds_valid != 0,
        min_x: meta.min_x,
        min_y: meta.min_y,
        min_z: meta.min_z,
        max_x: meta.max_x,
        max_y: meta.max_y,
        max_z: meta.max_z,
        point_count: meta.point_count as usize,
    }
}

fn compute_xyz_bounds(points: &[LtMapPointXyz]) -> LoadedMapMetadata {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut finite_count = 0usize;
    for p in points {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        min_z = min_z.min(z);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
        max_z = max_z.max(z);
        finite_count += 1;
    }
    if finite_count == 0 {
        return LoadedMapMetadata::default();
    }
    LoadedMapMetadata {
        bounds_valid: true,
        min_x,
        min_y,
        min_z,
        max_x,
        max_y,
        max_z,
        point_count: finite_count,
    }
}

fn xyz_to_chunk_points(points: &[LtMapPointXyz]) -> Vec<ChunkPoint> {
    points
        .iter()
        .map(|p| ChunkPoint {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: 0.0,
        })
        .collect()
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

fn atomic_write_bytes(final_path: &Path, bytes: &[u8]) -> bool {
    let seq = CHUNK_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let mut tmp_os = final_path.as_os_str().to_os_string();
    tmp_os.push(format!(".{}.{}.tmp", std::process::id(), seq));
    let tmp_path = PathBuf::from(tmp_os);
    let ok = File::create(&tmp_path)
        .and_then(|file| {
            let mut writer = BufWriter::new(file);
            writer.write_all(bytes)?;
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
    let _ = fs::remove_file(final_path);
    if fs::rename(&tmp_path, final_path).is_ok() {
        return true;
    }
    let _ = fs::remove_file(&tmp_path);
    false
}

/// Pure-Rust spatial chunk store partitioning `map.pcd` into
/// `<map_dir>/.chunks/manifest.bin` + `c_<cx>_<cy>.bin` and streaming
/// robot-centered neighborhoods via a thread-safe LRU cache.
pub struct SpatialChunkStore {
    inner: ChunkStore,
    chunks_dir: PathBuf,
    metadata: LoadedMapMetadata,
}

impl Default for SpatialChunkStore {
    fn default() -> Self {
        Self::new(Self::DEFAULT_MAX_CACHED_TILES)
    }
}

impl SpatialChunkStore {
    pub const DEFAULT_CHUNK_SIZE_M: f32 = DEFAULT_CHUNK_SIZE_M;
    pub const DEFAULT_LOAD_RADIUS_M: f32 = 45.0;
    pub const DEFAULT_MIN_POINTS_FOR_CHUNKING: usize = DEFAULT_MIN_POINTS_FOR_CHUNKING;
    pub const DEFAULT_MAX_CACHED_TILES: usize = 64;

    pub fn new(max_cached_tiles: usize) -> Self {
        Self {
            inner: ChunkStore::new(max_cached_tiles),
            chunks_dir: PathBuf::new(),
            metadata: LoadedMapMetadata::default(),
        }
    }

    pub fn open_or_build(
        &mut self,
        pcd_path: &Path,
        chunk_size_m: f32,
        min_points_for_chunking: usize,
    ) -> ChunkOpenResult {
        self.open_or_build_with_xyz_hook(pcd_path, chunk_size_m, min_points_for_chunking, |_| {})
    }

    /// Like [`Self::open_or_build`], invoking `on_loaded_xyz` once with the already-parsed
    /// `map.pcd` slice whenever a cold open read `pcd_path` from disk (so callers such as
    /// BBS3D can build their pyramid directly without re-reading `map.pcd`).
    pub fn open_or_build_with_xyz_hook<F>(
        &mut self,
        pcd_path: &Path,
        chunk_size_m: f32,
        min_points_for_chunking: usize,
        on_loaded_xyz: F,
    ) -> ChunkOpenResult
    where
        F: FnOnce(&[LtMapPointXyz]),
    {
        let mut result = ChunkOpenResult::default();
        let chunk_size_m = clamp_chunk_size(chunk_size_m);
        self.chunks_dir = pcd_path
            .parent()
            .unwrap_or_else(|| Path::new(""))
            .join(".chunks");
        self.metadata = LoadedMapMetadata::default();

        match self
            .inner
            .try_open_manifest(pcd_path, chunk_size_m, min_points_for_chunking)
        {
            Err(_) => {
                result.error = "map_pcd_stat_failed".to_owned();
                return result;
            }
            Ok(Some(meta)) => {
                self.metadata = from_lt_metadata(meta);
                result.ok = true;
                result.chunked = true;
                result.built_fresh = false;
                result.metadata = self.metadata;
                return result;
            }
            Ok(None) => {}
        }

        let Some((pcd_size, pcd_mtime_ns)) = file_stamp(pcd_path) else {
            result.error = "map_pcd_stat_failed".to_owned();
            return result;
        };
        let Ok(xyz_points) = load_pcd_file(pcd_path) else {
            result.error = "map_icp_pcd_load_failed".to_owned();
            return result;
        };

        let out = self.build_from_xyz_slice(
            pcd_path,
            &xyz_points,
            chunk_size_m,
            min_points_for_chunking,
            pcd_size,
            pcd_mtime_ns,
        );
        if out.ok {
            on_loaded_xyz(&xyz_points);
        }
        out
    }

    fn build_from_xyz_slice(
        &mut self,
        pcd_path: &Path,
        xyz_points: &[LtMapPointXyz],
        chunk_size_m: f32,
        min_points_for_chunking: usize,
        pcd_size: u64,
        pcd_mtime_ns: i64,
    ) -> ChunkOpenResult {
        let mut result = ChunkOpenResult::default();
        let plan = build_spatial_chunk_plan(
            xyz_points,
            chunk_size_m,
            min_points_for_chunking,
            pcd_size,
            pcd_mtime_ns,
        );

        let meta = compute_xyz_bounds(xyz_points);
        self.metadata = meta;
        result.metadata = meta;

        if plan.finite_point_count == 0 {
            result.error = "map_pcd_empty".to_owned();
            return result;
        }

        if !plan.should_write {
            result.ok = true;
            result.chunked = false;
            result.direct_cloud = xyz_to_chunk_points(xyz_points);
            return result;
        }

        let mut wrote_all = fs::create_dir_all(&self.chunks_dir).is_ok();
        if wrote_all {
            for tile in &plan.tiles {
                let tile_path = self.chunks_dir.join(format!("c_{}_{}.bin", tile.cx, tile.cy));
                if !atomic_write_bytes(&tile_path, &tile.payload_bytes) {
                    wrote_all = false;
                    break;
                }
            }
        }
        if wrote_all {
            let manifest_path = self.chunks_dir.join("manifest.bin");
            wrote_all = atomic_write_bytes(&manifest_path, &plan.manifest_bytes);
        }

        if wrote_all {
            if let Ok(Some(opened_meta)) =
                self.inner
                    .try_open_manifest(pcd_path, plan.chunk_size_m, min_points_for_chunking)
            {
                self.metadata = from_lt_metadata(opened_meta);
                result.metadata = self.metadata;
                result.ok = true;
                result.chunked = true;
                result.built_fresh = true;
                return result;
            }
        }

        // Fallback to direct in-memory cloud when directory is read-only.
        result.ok = true;
        result.chunked = false;
        result.direct_cloud = xyz_to_chunk_points(xyz_points);
        result
    }

    pub fn load_radius(&self, center_x: f64, center_y: f64, radius_m: f64) -> Vec<ChunkPoint> {
        if !self.inner.is_open() {
            return Vec::new();
        }
        let est = self
            .inner
            .estimate_radius_points(center_x, center_y, radius_m);
        if est == 0 {
            return Vec::new();
        }
        let mut buf = vec![LtSlamChunkPoint::default(); est];
        let count = match self.inner.load_radius(center_x, center_y, radius_m, &mut buf) {
            Ok(n) => n,
            Err(needed) => {
                buf.resize(needed, LtSlamChunkPoint::default());
                match self.inner.load_radius(center_x, center_y, radius_m, &mut buf) {
                    Ok(n) => n,
                    Err(_) => return Vec::new(),
                }
            }
        };
        buf.truncate(count);
        buf.into_iter().map(ChunkPoint::from).collect()
    }

    pub fn nearest_tile_center(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        self.inner.nearest_tile_center(x, y)
    }

    pub fn is_open(&self) -> bool {
        self.inner.is_open()
    }

    pub fn chunk_size_m(&self) -> f32 {
        self.inner.chunk_size_m()
    }

    pub fn metadata(&self) -> &LoadedMapMetadata {
        &self.metadata
    }

    pub fn total_tile_count(&self) -> usize {
        self.inner.total_tile_count()
    }

    pub fn cached_tile_count(&self) -> usize {
        self.inner.cached_tile_count()
    }

    pub fn chunks_dir(&self) -> &Path {
        &self.chunks_dir
    }
}

#[cfg(test)]
mod tests {
    use std::time::{SystemTime, UNIX_EPOCH};

    use lingtu_map_core_rs::pcd::encode_binary_xyz_pcd;

    use super::*;

    fn temp_dir(prefix: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}", std::process::id()));
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    #[test]
    fn cold_warm_radius_and_small_map_contracts() {
        let dir = temp_dir("lingtu-slam-chunks");

        // Small map stays direct in memory below threshold.
        let small_pcd = dir.join("small.pcd");
        let small_pts: Vec<LtMapPointXyz> = (0..100)
            .map(|i| LtMapPointXyz {
                x: i as f32 * 0.1,
                y: 0.0,
                z: 0.5,
            })
            .collect();
        fs::write(&small_pcd, encode_binary_xyz_pcd(&small_pts)).unwrap();
        let mut small_store = SpatialChunkStore::default();
        let small_res = small_store.open_or_build(&small_pcd, 20.0, 500);
        assert!(small_res.ok);
        assert!(!small_res.chunked);
        assert!(!small_res.built_fresh);
        assert_eq!(small_res.direct_cloud.len(), 100);
        assert_eq!(small_res.metadata.point_count, 100);
        assert!(small_res.metadata.bounds_valid);

        // Multi-tile map above threshold partitions into .chunks/manifest.bin + tiles.
        let big_dir = dir.join("big");
        fs::create_dir_all(&big_dir).unwrap();
        let big_pcd = big_dir.join("map.pcd");
        let mut big_pts = Vec::new();
        for tile in 0..6 {
            let base = tile as f32 * 20.0;
            for ix in 0..20 {
                for iy in 0..10 {
                    big_pts.push(LtMapPointXyz {
                        x: base + ix as f32 * 0.5,
                        y: base + iy as f32 * 0.5,
                        z: 0.2,
                    });
                }
            }
        }
        fs::write(&big_pcd, encode_binary_xyz_pcd(&big_pts)).unwrap();

        let mut cold_store = SpatialChunkStore::default();
        let cold = cold_store.open_or_build(&big_pcd, 20.0, 500);
        assert!(cold.ok && cold.chunked && cold.built_fresh);
        assert_eq!(cold.metadata.point_count, big_pts.len());
        assert_eq!(cold_store.total_tile_count(), 6);
        assert!(cold_store.is_open());
        assert!(cold_store.chunks_dir().join("manifest.bin").is_file());

        // Warm open hits manifest.bin without rebuilding.
        let mut warm_store = SpatialChunkStore::default();
        let warm = warm_store.open_or_build(&big_pcd, 20.0, 500);
        assert!(warm.ok && warm.chunked && !warm.built_fresh);
        assert_eq!(warm.metadata.point_count, big_pts.len());
        assert_eq!(warm_store.total_tile_count(), 6);

        // Radius load only returns local neighborhood around (0, 0).
        let near_origin = warm_store.load_radius(0.0, 0.0, 15.0);
        assert!(!near_origin.is_empty());
        assert!(near_origin.len() < big_pts.len() / 2);
        for pt in &near_origin {
            assert!((pt.x as f64).hypot(pt.y as f64) <= 17.5);
        }
        assert!(warm_store.cached_tile_count() >= 1);

        let nearest = warm_store.nearest_tile_center(102.0, 102.0).unwrap();
        assert!((nearest.0 - 110.0).abs() < 1e-6);
        assert!((nearest.1 - 110.0).abs() < 1e-6);

        // Missing file reports exact stat error.
        let missing = warm_store.open_or_build(&dir.join("missing.pcd"), 20.0, 500);
        assert!(!missing.ok && missing.error == "map_pcd_stat_failed");

        let _ = fs::remove_dir_all(&dir);
    }
}
