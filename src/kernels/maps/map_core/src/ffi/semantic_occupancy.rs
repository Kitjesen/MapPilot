use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::RwLock;

use crate::common::{
    MapError, LT_MAP_ERR_INVALID_ARG, LT_MAP_ERR_NO_MATCH, LT_MAP_ERR_NULL_PTR, LT_MAP_OK,
};
use crate::ffi::{
    clear_last_error, cloud_slice_from_raw, ffi_guard, ffi_ptr_guard, record_err,
    slice_from_raw_opt, str_from_raw, LtMapCloudView,
};
use crate::semantic_occupancy::{
    LtMapSemOccConfig, LtMapSemOccUpdateStats, LtMapSemOccVoxel, SemOccWriteError,
    SemanticChunkInput, SemanticMapChunk, SemanticMapMetadata, SemanticObservationInput,
    SemanticOccupancyLayer,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapSemOccObservationMeta {
    pub cloud_frame_id: *const c_char,
    pub cloud_frame_id_len: usize,
    pub labels: *const u16,
    pub labels_len: usize,
    pub label_frame_id: *const c_char,
    pub label_frame_id_len: usize,
    pub taxonomy: *const c_char,
    pub taxonomy_len: usize,
    pub cloud_stamp_ns: i64,
    pub label_stamp_ns: i64,
    pub sensor_origin_x_m: f64,
    pub sensor_origin_y_m: f64,
    pub sensor_origin_z_m: f64,
    pub sequence: u64,
    pub expected_generation: u64,
    pub taxonomy_version: u32,
    pub full_map: u8,
    pub _pad: [u8; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapSemOccChunkView {
    pub generation: u64,
    pub offset: usize,
    pub total_voxels: usize,
    pub count: usize,
    pub voxel_size_m: f32,
    pub taxonomy_version: u32,
    pub complete: u8,
    pub _pad: [u8; 7],
    pub frame_id: *const c_char,
    pub frame_id_len: usize,
    pub taxonomy: *const c_char,
    pub taxonomy_len: usize,
    pub index_x: *const i32,
    pub index_y: *const i32,
    pub index_z: *const i32,
    pub center_x_m: *const f32,
    pub center_y_m: *const f32,
    pub center_z_m: *const f32,
    pub occupancy_probability: *const f32,
    pub hit_count: *const u32,
    pub miss_count: *const u32,
    pub point_count: *const u32,
    pub mean_x_m: *const f32,
    pub mean_y_m: *const f32,
    pub mean_z_m: *const f32,
    pub covariance_xx: *const f32,
    pub covariance_xy: *const f32,
    pub covariance_xz: *const f32,
    pub covariance_yy: *const f32,
    pub covariance_yz: *const f32,
    pub covariance_zz: *const f32,
    pub dominant_label: *const u16,
    pub semantic_confidence: *const f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapSemOccMetadataView {
    pub generation: u64,
    pub voxel_count: usize,
    pub voxel_size_m: f32,
    pub taxonomy_version: u32,
    pub frame_id: *const c_char,
    pub frame_id_len: usize,
    pub taxonomy: *const c_char,
    pub taxonomy_len: usize,
}

pub struct LtMapSemOccHandle {
    config: LtMapSemOccConfig,
    inner: RwLock<SemanticOccupancyLayer>,
}

pub struct LtMapSemOccChunkHandle {
    chunk: SemanticMapChunk,
}

pub struct LtMapSemOccMetadataHandle {
    metadata: SemanticMapMetadata,
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_config_size() -> usize {
    std::mem::size_of::<LtMapSemOccConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_voxel_size() -> usize {
    std::mem::size_of::<LtMapSemOccVoxel>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_update_stats_size() -> usize {
    std::mem::size_of::<LtMapSemOccUpdateStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_observation_meta_size() -> usize {
    std::mem::size_of::<LtMapSemOccObservationMeta>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_chunk_view_size() -> usize {
    std::mem::size_of::<LtMapSemOccChunkView>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_metadata_view_size() -> usize {
    std::mem::size_of::<LtMapSemOccMetadataView>()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_create(
    config: *const LtMapSemOccConfig,
) -> *mut LtMapSemOccHandle {
    ffi_ptr_guard(|| {
        if config.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null SemanticOccupancyConfig pointer".to_string(),
            });
        }
        let cfg = unsafe { *config };
        let layer = SemanticOccupancyLayer::new(cfg)?;
        Ok(Box::into_raw(Box::new(LtMapSemOccHandle {
            config: cfg,
            inner: RwLock::new(layer),
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_destroy(handle: *mut LtMapSemOccHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_reset(handle: *mut LtMapSemOccHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null semantic occupancy handle".to_string(),
            });
        }
        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.reset() {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_update(
    handle: *mut LtMapSemOccHandle,
    cloud: *const LtMapCloudView,
    meta: *const LtMapSemOccObservationMeta,
    stats_out: *mut LtMapSemOccUpdateStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || cloud.is_null() || meta.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_update".to_string(),
            });
        }
        let m = unsafe { &*meta };
        let cs = match unsafe { cloud_slice_from_raw(&*cloud) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let labels = if m.labels_len == 0 {
            &[]
        } else if m.labels.is_null() || m.labels_len != cs.point_count {
            return record_err(MapError {
                code: LT_MAP_ERR_INVALID_ARG,
                message: "semantic label count must equal point count or be empty".to_string(),
            });
        } else {
            match unsafe { slice_from_raw_opt(m.labels, m.labels_len) } {
                Ok(s) => s,
                Err(e) => return record_err(e),
            }
        };
        let cloud_frame_id = match unsafe { str_from_raw(m.cloud_frame_id, m.cloud_frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let label_frame_id = match unsafe { str_from_raw(m.label_frame_id, m.label_frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let taxonomy = match unsafe { str_from_raw(m.taxonomy, m.taxonomy_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };

        let obs = SemanticObservationInput {
            cloud: &cs,
            cloud_frame_id,
            cloud_stamp_ns: m.cloud_stamp_ns,
            sensor_origin_x_m: m.sensor_origin_x_m,
            sensor_origin_y_m: m.sensor_origin_y_m,
            sensor_origin_z_m: m.sensor_origin_z_m,
            full_map: m.full_map != 0,
            labels,
            label_stamp_ns: m.label_stamp_ns,
            label_frame_id,
            taxonomy,
            taxonomy_version: m.taxonomy_version,
            sequence: m.sequence,
            expected_generation: m.expected_generation,
        };

        let cfg = unsafe { &(*handle).config };
        let prepared = match SemanticOccupancyLayer::prepare_update(cfg, &obs) {
            Ok(p) => p,
            Err(e) => return record_err(e),
        };

        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.apply_prepared_update(prepared) {
            Ok(stats) => {
                if !stats_out.is_null() {
                    unsafe { *stats_out = stats };
                }
                clear_last_error();
                LT_MAP_OK
            }
            Err(SemOccWriteError::GenerationMismatch { expected, actual }) => {
                if !stats_out.is_null() {
                    unsafe {
                        *stats_out = LtMapSemOccUpdateStats {
                            generation_before: actual,
                            generation_after: actual,
                            ..Default::default()
                        };
                    }
                }
                record_err(MapError {
                    code: LT_MAP_ERR_NO_MATCH,
                    message: format!(
                        "semantic map generation mismatch: expected {expected}, actual {actual}"
                    ),
                })
            }
            Err(SemOccWriteError::Map(e)) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_replace(
    handle: *mut LtMapSemOccHandle,
    chunk: *const LtMapSemOccChunkView,
    expected_generation: u64,
    stats_out: *mut LtMapSemOccUpdateStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || chunk.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_replace".to_string(),
            });
        }
        let c = unsafe { &*chunk };
        let frame_id = match unsafe { str_from_raw(c.frame_id, c.frame_id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let taxonomy = match unsafe { str_from_raw(c.taxonomy, c.taxonomy_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let n = c.count;
        macro_rules! raw_slice {
            ($ptr:expr) => {
                match unsafe { slice_from_raw_opt($ptr, n) } {
                    Ok(s) => s,
                    Err(e) => return record_err(e),
                }
            };
        }
        let input = SemanticChunkInput {
            generation: c.generation,
            offset: c.offset,
            total_voxels: c.total_voxels,
            complete: c.complete != 0,
            voxel_size_m: c.voxel_size_m,
            frame_id,
            taxonomy,
            taxonomy_version: c.taxonomy_version,
            index_x: raw_slice!(c.index_x),
            index_y: raw_slice!(c.index_y),
            index_z: raw_slice!(c.index_z),
            center_x_m: raw_slice!(c.center_x_m),
            center_y_m: raw_slice!(c.center_y_m),
            center_z_m: raw_slice!(c.center_z_m),
            occupancy_probability: raw_slice!(c.occupancy_probability),
            hit_count: raw_slice!(c.hit_count),
            miss_count: raw_slice!(c.miss_count),
            point_count: raw_slice!(c.point_count),
            mean_x_m: raw_slice!(c.mean_x_m),
            mean_y_m: raw_slice!(c.mean_y_m),
            mean_z_m: raw_slice!(c.mean_z_m),
            covariance_xx: raw_slice!(c.covariance_xx),
            covariance_xy: raw_slice!(c.covariance_xy),
            covariance_xz: raw_slice!(c.covariance_xz),
            covariance_yy: raw_slice!(c.covariance_yy),
            covariance_yz: raw_slice!(c.covariance_yz),
            covariance_zz: raw_slice!(c.covariance_zz),
            dominant_label: raw_slice!(c.dominant_label),
            semantic_confidence: raw_slice!(c.semantic_confidence),
        };

        let cfg = unsafe { &(*handle).config };
        let prepared = match SemanticOccupancyLayer::prepare_replace(cfg, &input) {
            Ok(p) => p,
            Err(e) => return record_err(e),
        };

        let mut guard = unsafe { (*handle).inner.write().unwrap_or_else(|e| e.into_inner()) };
        match guard.apply_prepared_replace(prepared, expected_generation) {
            Ok(stats) => {
                if !stats_out.is_null() {
                    unsafe { *stats_out = stats };
                }
                clear_last_error();
                LT_MAP_OK
            }
            Err(SemOccWriteError::GenerationMismatch { expected, actual }) => {
                if !stats_out.is_null() {
                    unsafe {
                        *stats_out = LtMapSemOccUpdateStats {
                            generation_before: actual,
                            generation_after: actual,
                            ..Default::default()
                        };
                    }
                }
                record_err(MapError {
                    code: LT_MAP_ERR_NO_MATCH,
                    message: format!(
                        "semantic map generation mismatch: expected {expected}, actual {actual}"
                    ),
                })
            }
            Err(SemOccWriteError::Map(e)) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_lookup(
    handle: *const LtMapSemOccHandle,
    x_m: f32,
    y_m: f32,
    z_m: f32,
    found_out: *mut u8,
    voxel_out: *mut LtMapSemOccVoxel,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || found_out.is_null() || voxel_out.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_lookup".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        match guard.lookup(x_m, y_m, z_m) {
            Ok(Some(voxel)) => {
                unsafe {
                    *found_out = 1;
                    *voxel_out = voxel;
                }
                clear_last_error();
                LT_MAP_OK
            }
            Ok(None) => {
                unsafe { *found_out = 0 };
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_query_radius_chunk(
    handle: *const LtMapSemOccHandle,
    center_x_m: f32,
    center_y_m: f32,
    center_z_m: f32,
    radius_m: f32,
    min_occupancy_probability: f32,
) -> *mut LtMapSemOccChunkHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null semantic occupancy handle".to_string(),
            });
        }
        let cfg = unsafe { &(*handle).config };
        let params = SemanticOccupancyLayer::prepare_query_radius(
            cfg,
            center_x_m,
            center_y_m,
            center_z_m,
            radius_m,
            min_occupancy_probability,
        )?;
        let (header, matches) = {
            let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
            guard.collect_query_radius(&params)?
        };
        let chunk = SemanticOccupancyLayer::finalize_query_radius(header, matches);
        Ok(Box::into_raw(Box::new(LtMapSemOccChunkHandle { chunk })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_snapshot_chunk(
    handle: *const LtMapSemOccHandle,
    offset: usize,
    limit: usize,
    min_occupancy_probability: f32,
) -> *mut LtMapSemOccChunkHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null semantic occupancy handle".to_string(),
            });
        }
        let safe_min =
            SemanticOccupancyLayer::validate_snapshot_params(limit, min_occupancy_probability)?;
        let (header, voxels) = {
            let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
            guard.collect_snapshot(min_occupancy_probability, safe_min)
        };
        let chunk = SemanticOccupancyLayer::finalize_snapshot(header, voxels, offset, limit);
        Ok(Box::into_raw(Box::new(LtMapSemOccChunkHandle { chunk })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_chunk_get(
    handle: *const LtMapSemOccChunkHandle,
    out: *mut LtMapSemOccChunkView,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_chunk_get".to_string(),
            });
        }
        let c = unsafe { &(*handle).chunk };
        unsafe {
            *out = LtMapSemOccChunkView {
                generation: c.generation,
                offset: c.offset,
                total_voxels: c.total_voxels,
                count: c.len(),
                voxel_size_m: c.voxel_size_m,
                taxonomy_version: c.taxonomy_version,
                complete: u8::from(c.complete),
                _pad: [0; 7],
                frame_id: c.frame_id.as_ptr() as *const c_char,
                frame_id_len: c.frame_id.len(),
                taxonomy: c.taxonomy.as_ptr() as *const c_char,
                taxonomy_len: c.taxonomy.len(),
                index_x: c.index_x.as_ptr(),
                index_y: c.index_y.as_ptr(),
                index_z: c.index_z.as_ptr(),
                center_x_m: c.center_x_m.as_ptr(),
                center_y_m: c.center_y_m.as_ptr(),
                center_z_m: c.center_z_m.as_ptr(),
                occupancy_probability: c.occupancy_probability.as_ptr(),
                hit_count: c.hit_count.as_ptr(),
                miss_count: c.miss_count.as_ptr(),
                point_count: c.point_count.as_ptr(),
                mean_x_m: c.mean_x_m.as_ptr(),
                mean_y_m: c.mean_y_m.as_ptr(),
                mean_z_m: c.mean_z_m.as_ptr(),
                covariance_xx: c.covariance_xx.as_ptr(),
                covariance_xy: c.covariance_xy.as_ptr(),
                covariance_xz: c.covariance_xz.as_ptr(),
                covariance_yy: c.covariance_yy.as_ptr(),
                covariance_yz: c.covariance_yz.as_ptr(),
                covariance_zz: c.covariance_zz.as_ptr(),
                dominant_label: c.dominant_label.as_ptr(),
                semantic_confidence: c.semantic_confidence.as_ptr(),
            };
        }
        clear_last_error();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_chunk_destroy(handle: *mut LtMapSemOccChunkHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_metadata(
    handle: *const LtMapSemOccHandle,
) -> *mut LtMapSemOccMetadataHandle {
    ffi_ptr_guard(|| {
        if handle.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null semantic occupancy handle".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        let metadata = guard.metadata();
        Ok(Box::into_raw(Box::new(LtMapSemOccMetadataHandle { metadata })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_metadata_get(
    handle: *const LtMapSemOccMetadataHandle,
    out: *mut LtMapSemOccMetadataView,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_metadata_get".to_string(),
            });
        }
        let m = unsafe { &(*handle).metadata };
        unsafe {
            *out = LtMapSemOccMetadataView {
                generation: m.generation,
                voxel_count: m.voxel_count,
                voxel_size_m: m.voxel_size_m,
                taxonomy_version: m.taxonomy_version,
                frame_id: m.frame_id.as_ptr() as *const c_char,
                frame_id_len: m.frame_id.len(),
                taxonomy: m.taxonomy.as_ptr() as *const c_char,
                taxonomy_len: m.taxonomy.len(),
            };
        }
        clear_last_error();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_metadata_destroy(handle: *mut LtMapSemOccMetadataHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_generation(handle: *const LtMapSemOccHandle) -> u64 {
    if handle.is_null() {
        return 0;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    guard.generation()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_voxel_count(handle: *const LtMapSemOccHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
    guard.voxel_count()
}

#[no_mangle]
pub extern "C" fn lt_map_sem_occ_last_stats(
    handle: *const LtMapSemOccHandle,
    out: *mut LtMapSemOccUpdateStats,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_sem_occ_last_stats".to_string(),
            });
        }
        let guard = unsafe { (*handle).inner.read().unwrap_or_else(|e| e.into_inner()) };
        unsafe { *out = guard.last_stats() };
        clear_last_error();
        LT_MAP_OK
    })
}
