//! PCD import/crop, point-cloud source edits, grid/octomap/semantic artifact builds, and voxel edits.

use std::fs;

use lingtu_map_core_rs::common::LtMapBounds;
use lingtu_map_core_rs::edit::{apply_source_edits, LtMapEditOperation};
use lingtu_map_core_rs::pcd::{filter_pcd_points, load_pcd_file, LtMapPcdFilterOptions};
use serde_json::{json, Map, Value};

use crate::save_coord::{build_2d_artifacts, prewarm_spatial_chunks, write_map_pcd_with_preview};
use crate::store::{
    atomic_commit_dir, copy_preserved_annotations, create_staging_dir, verify_staged_map_artifacts,
    write_text_atomic, MapLock,
};

use super::dispatch::{req_f64_or, req_str, req_str_or};
use super::*;

impl MapsService {
    pub fn import_pcd_json(
        &self,
        map_id: &str,
        source_path: &str,
        voxel_size: f64,
        bounds: LtMapBounds,
        cleanup_ops: &[LtMapEditOperation],
    ) -> String {
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("import_pcd", &e, "invalid_map_name"),
        };
        if source_path.is_empty() {
            return failure_json("import_pcd", "missing source_path", "missing_source_path");
        }
        let src = Path::new(source_path);
        let is_pcd = src
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("pcd"));
        if !src.is_file() || !is_pcd {
            return failure_json(
                "import_pcd",
                &format!("source PCD not found: {source_path}"),
                "source_pcd_not_found",
            );
        }
        let loaded = match load_pcd_file(src) {
            Ok(p) if !p.is_empty() => p,
            Ok(_) => {
                return failure_json(
                    "import_pcd",
                    &format!("source PCD has no readable XYZ points: {source_path}"),
                    "source_pcd_unreadable",
                );
            }
            Err(e) => return failure_json("import_pcd", &e.message, "source_pcd_unreadable"),
        };
        let mut filtered = filter_pcd_points(
            &loaded,
            &LtMapPcdFilterOptions {
                voxel_size,
                bounds,
                invert_bounds: 0,
                _pad: [0; 7],
            },
        );
        if !cleanup_ops.is_empty() && !filtered.is_empty() {
            let edited = match apply_source_edits(&filtered, cleanup_ops) {
                Ok(r) => r,
                Err(e) => return failure_json("import_pcd", &e.message, "invalid_operations"),
            };
            let mut cleaned = Vec::with_capacity(edited.selected.len());
            for idx in edited.selected {
                if idx < filtered.len() {
                    cleaned.push(filtered[idx]);
                } else if idx - filtered.len() < edited.appended.len() {
                    cleaned.push(edited.appended[idx - filtered.len()]);
                }
            }
            filtered = cleaned;
        }
        if filtered.is_empty() {
            return failure_json(
                "import_pcd",
                "all points were removed by import filters",
                "empty_after_filter",
            );
        }
        if self.store.active_map_id() == id {
            return failure_json(
                "import_pcd",
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            );
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "import-pcd") else {
            return failure_json(
                "import_pcd",
                &format!("map write in progress: {id}"),
                "build_in_progress",
            );
        };
        if self.store.active_map_id() == id {
            return failure_json(
                "import_pcd",
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            );
        }
        let map_dir = match self.store.map_path(&id) {
            Ok(d) => d,
            Err(e) => return failure_json("import_pcd", &e, "invalid_map_name"),
        };
        let staging = match create_staging_dir(self.store.root_dir(), "save_staging", &id) {
            Ok(g) => g,
            Err(e) => return failure_json("import_pcd", &e, "pcd_write_failed"),
        };
        let staging_dir = staging.path().to_path_buf();
        if let Err(e) = write_map_pcd_with_preview(&staging_dir, &filtered) {
            return failure_json("import_pcd", &e, "pcd_write_failed");
        }
        // Non-fatal: slamd falls back to cold chunk build if unavailable.
        let _ = prewarm_spatial_chunks(&staging_dir.join("map.pcd"), &filtered);
        if let Err(e) = copy_preserved_annotations(&map_dir, &staging_dir) {
            return failure_json("import_pcd", &e, "source_map_commit_failed");
        }
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("import_pcd", &e, "source_map_commit_failed"),
        };
        if let Err(e) =
            write_text_atomic(&staging_dir.join(".content_epoch"), &format!("{epoch}\n"))
        {
            return failure_json("import_pcd", &e, "source_map_commit_failed");
        }
        let now_dur = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        let build_id = format!("SOURCE_MAP_IMPORT_{}", now_dur.as_micros());
        let meta = json!({
            "schema_version": "lingtu.saved_map_artifacts.v1",
            "metadata_state": "ready",
            "invalidated": false,
            "created_at": now_dur.as_millis().to_string(),
            "map_name": id,
            "map_dir": map_dir.to_string_lossy(),
            "frame_id": "map",
            "data_source": "import_pcd",
            "source_profile": "import_pcd",
            "build_mode": "pcd_native",
            "source": "lingtu_maps_pipeline",
            "point_count": filtered.len(),
            "artifacts": {
                "map_pcd": {
                    "path": "map.pcd",
                    "frame_id": "map",
                    "data_source": "import_pcd",
                    "source_profile": "import_pcd",
                }
            },
            "activation_ready": true,
        });
        if let Err(e) = write_text_atomic(&staging_dir.join("metadata.json"), &format!("{meta}\n"))
        {
            return failure_json("import_pcd", &e, "source_map_commit_failed");
        }
        if let Err(e) = verify_staged_map_artifacts(&staging_dir) {
            return failure_json("import_pcd", &e, "source_map_commit_failed");
        }
        if let Err(e) = atomic_commit_dir(self.store.root_dir(), &id, staging, &map_dir, true) {
            return failure_json("import_pcd", &e, "source_map_commit_failed");
        }
        let pcd_path = map_dir.join("map.pcd");
        let activation = self.store.check_map_activation_unlocked(&id, false);
        let ready_reason = if activation.ok {
            Value::Null
        } else {
            json!(activation.blockers.join("; "))
        };
        json!({
            "action": "import_pcd",
            "success": true,
            "status": if activation.ok { "ready" } else { "partial" },
            "transactional_visibility": "staged_until_commit",
            "map_id": id,
            "build_id": build_id,
            "content_epoch": epoch,
            "map_dir": map_dir.to_string_lossy(),
            "pcd": pcd_path.to_string_lossy(),
            "source_path": source_path,
            "point_count": filtered.len(),
            "backup": Value::Null,
            "activation_ready": activation.ok,
            "activation_ready_reason": ready_reason,
        })
        .to_string()
    }

    pub fn crop_pcd_json(
        &self,
        map_id: &str,
        bounds: LtMapBounds,
        invert: bool,
        voxel_size: f64,
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("crop_pcd", &e, "map_not_found"),
        };
        if self.store.active_map_id() == id {
            return failure_json("crop_pcd", &format!("active map conflict: {id}"), "active_map_conflict");
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "crop-pcd") else {
            return failure_json("crop_pcd", &format!("map write in progress: {id}"), "build_in_progress");
        };
        let pcd_path = dir.join("map.pcd");
        let pts = match load_pcd_file(&pcd_path) {
            Ok(p) => p,
            Err(e) => return failure_json("crop_pcd", &e.message, "map_pcd_unreadable"),
        };
        let filtered = filter_pcd_points(
            &pts,
            &LtMapPcdFilterOptions {
                voxel_size,
                bounds,
                invert_bounds: u8::from(invert),
                _pad: [0; 7],
            },
        );
        if filtered.is_empty() {
            return failure_json("crop_pcd", "crop would remove all map points", "empty_after_crop");
        }
        if let Err(e) = write_map_pcd_with_preview(&dir, &filtered) {
            return failure_json("crop_pcd", &e, "io_error");
        }
        let _ = prewarm_spatial_chunks(&pcd_path, &filtered);
        for stale in STALE_DERIVED_FILES {
            let _ = fs::remove_file(dir.join(stale));
        }
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("crop_pcd", &e, "io_error"),
        };
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json("crop_pcd", &e, "io_error");
        }
        let prev_meta = fs::read_to_string(dir.join("metadata.json"))
            .ok()
            .and_then(|t| serde_json::from_str::<Value>(&t).ok());
        let frame_id = prev_meta
            .as_ref()
            .and_then(|m| m.get("frame_id").and_then(Value::as_str))
            .filter(|s| !s.is_empty())
            .unwrap_or("map")
            .to_owned();
        let data_source = prev_meta
            .as_ref()
            .and_then(|m| m.get("data_source").and_then(Value::as_str))
            .filter(|s| !s.is_empty())
            .unwrap_or("crop_pcd")
            .to_owned();
        let source_profile = prev_meta
            .as_ref()
            .and_then(|m| m.get("source_profile").and_then(Value::as_str))
            .filter(|s| !s.is_empty())
            .unwrap_or("crop_pcd")
            .to_owned();
        let meta = json!({
            "schema_version": "lingtu.saved_map_artifacts.v1",
            "metadata_state": "ready",
            "invalidated": false,
            "created_at": now_millis().to_string(),
            "map_name": id,
            "map_dir": dir.to_string_lossy(),
            "frame_id": frame_id,
            "data_source": data_source,
            "source_profile": source_profile,
            "build_mode": "pcd_native",
            "point_count": filtered.len(),
            "artifacts": {
                "map_pcd": {
                    "path": "map.pcd",
                    "frame_id": frame_id,
                    "data_source": data_source,
                    "source_profile": source_profile,
                }
            },
        });
        let _ = write_text_atomic(&dir.join("metadata.json"), &format!("{meta}\n"));
        let activation = self.store.check_map_activation_unlocked(&id, false);
        let removed_points = pts.len().saturating_sub(filtered.len());
        json!({
            "action": "crop_pcd",
            "success": true,
            "map_id": id,
            "content_epoch": epoch,
            "before_points": pts.len(),
            "after_points": filtered.len(),
            "point_count": filtered.len(),
            "removed_points": removed_points,
            "activation_ready": activation.ok,
        })
        .to_string()
    }

    pub fn source_edits_json(
        &self,
        action: &str,
        map_id: &str,
        new_map_id: Option<&str>,
        expected_source_content_epoch: u64,
        ops: &[LtMapEditOperation],
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json(action, &e, "map_not_found"),
        };
        let Some(_src_lock) = MapLock::try_acquire(self.store.root_dir(), &id, action) else {
            return failure_json(action, &format!("map write in progress: {id}"), "build_in_progress");
        };
        let Some(src_rec) = self.store.get_map_record(&id) else {
            return failure_json(action, &format!("map not found: {id}"), "map_not_found");
        };
        if expected_source_content_epoch > 0
            && expected_source_content_epoch != src_rec.content_epoch as u64
        {
            return failure_json(
                action,
                "source map content epoch mismatch; reload before editing",
                "source_epoch_mismatch",
            );
        }
        let frame_id = if src_rec.frame_id.is_empty() {
            "map".to_owned()
        } else {
            src_rec.frame_id.clone()
        };
        let pts = match load_pcd_file(&dir.join("map.pcd")) {
            Ok(p) => p,
            Err(e) => return failure_json(action, &e.message, "map_pcd_unreadable"),
        };
        let edited = match apply_source_edits(&pts, ops) {
            Ok(r) => r,
            Err(e) => return failure_json(action, &e.message, "invalid_operations"),
        };
        let mut kept_orig = vec![false; pts.len()];
        let mut out_pts = Vec::with_capacity(edited.selected.len());
        let mut kept_orig_count = 0usize;
        for &idx in &edited.selected {
            if idx < pts.len() {
                if !kept_orig[idx] {
                    kept_orig[idx] = true;
                    kept_orig_count += 1;
                }
                out_pts.push(pts[idx]);
            } else if idx - pts.len() < edited.appended.len() {
                out_pts.push(edited.appended[idx - pts.len()]);
            }
        }
        let removed_points = pts.len().saturating_sub(kept_orig_count);
        let added_points = edited.appended.len();

        if let Some(target_name) = new_map_id {
            let dst_id = match MapStore::normalize_map_id(target_name) {
                Ok(n) => n,
                Err(e) => return failure_json(action, &e, "invalid_map_name"),
            };
            if dst_id == id {
                return failure_json(
                    action,
                    "new_map_id must differ from source map_id",
                    "target_exists",
                );
            }
            if out_pts.is_empty() {
                return failure_json(action, "edits would remove every map point", "empty_after_crop");
            }
            let Some(_dst_lock) =
                MapLock::try_acquire(self.store.root_dir(), &dst_id, "save-edited-source")
            else {
                return failure_json(
                    action,
                    &format!("map write in progress: {dst_id}"),
                    "build_in_progress",
                );
            };
            let dst_dir = self.store.root_dir().join(&dst_id);
            if dst_dir.exists() {
                return failure_json(
                    action,
                    &format!("target map already exists: {dst_id}"),
                    "target_exists",
                );
            }
            let staging = match create_staging_dir(self.store.root_dir(), "save_staging", &dst_id) {
                Ok(g) => g,
                Err(e) => return failure_json(action, &e, "io_error"),
            };
            let staging_dir = staging.path().to_path_buf();
            if let Err(e) = write_map_pcd_with_preview(&staging_dir, &out_pts) {
                return failure_json(action, &e, "io_error");
            }
            let _ = prewarm_spatial_chunks(&staging_dir.join("map.pcd"), &out_pts);
            let _ = build_2d_artifacts(&staging_dir, &out_pts);
            let src_nogo = dir.join(NO_GO_FILENAME);
            if src_nogo.is_file() {
                if let Err(e) = fs::copy(&src_nogo, staging_dir.join(NO_GO_FILENAME)) {
                    return failure_json(action, &e.to_string(), "io_error");
                }
            }
            let epoch = match self.store.allocate_content_epoch() {
                Ok(ep) => ep,
                Err(e) => return failure_json(action, &e, "io_error"),
            };
            if let Err(e) =
                write_text_atomic(&staging_dir.join(".content_epoch"), &format!("{epoch}\n"))
            {
                return failure_json(action, &e, "io_error");
            }
            let meta = json!({
                "schema_version": "lingtu.saved_map_artifacts.v1",
                "metadata_state": "ready",
                "invalidated": false,
                "created_at": now_millis().to_string(),
                "map_name": dst_id,
                "frame_id": frame_id,
                "data_source": "source_edit",
                "source_profile": "source_edit",
                "build_mode": "pcd_native",
                "source_map_id": id,
                "source_content_epoch": src_rec.content_epoch,
                "point_count": out_pts.len(),
                "artifacts": {
                    "map_pcd": {
                        "path": "map.pcd",
                        "frame_id": frame_id,
                        "data_source": "source_edit",
                        "source_profile": "source_edit",
                    }
                },
            });
            if let Err(e) =
                write_text_atomic(&staging_dir.join("metadata.json"), &format!("{meta}\n"))
            {
                return failure_json(action, &e, "io_error");
            }
            if let Err(e) = verify_staged_map_artifacts(&staging_dir) {
                return failure_json(action, &e, "io_error");
            }
            if let Err(e) =
                atomic_commit_dir(self.store.root_dir(), &dst_id, staging, &dst_dir, false)
            {
                let code = if e.contains("target exists") {
                    "target_exists"
                } else {
                    "io_error"
                };
                return failure_json(action, &e, code);
            }
            return json!({
                "action": action,
                "success": true,
                "map_id": dst_id,
                "source_map_id": id,
                "content_epoch": epoch,
                "source_content_epoch": src_rec.content_epoch,
                "frame_id": frame_id,
                "before_points": pts.len(),
                "after_points": out_pts.len(),
                "point_count": out_pts.len(),
                "removed_points": removed_points,
                "added_points": added_points,
                "saved_rays_preserved": false,
                "replayed": false,
                "build_options": {},
            })
            .to_string();
        }

        let preview_points = sample_xyz(&out_pts, PREVIEW_MAX_ROWS);
        let removed_pts: Vec<LtMapPointXyz> = pts
            .iter()
            .enumerate()
            .filter_map(|(i, p)| (!kept_orig[i]).then_some(*p))
            .collect();
        let preview_removed = sample_xyz(&removed_pts, PREVIEW_MAX_ROWS);
        let compat_points: Vec<[f32; 3]> = preview_points.iter().take(10_000).copied().collect();
        json!({
            "action": action,
            "success": true,
            "map_id": id,
            "source_content_epoch": src_rec.content_epoch,
            "frame_id": frame_id,
            "before_points": pts.len(),
            "after_points": out_pts.len(),
            "point_count": out_pts.len(),
            "removed_points": removed_points,
            "added_points": added_points,
            "preview_sample": {
                "max_points": PREVIEW_MAX_ROWS,
                "returned": preview_points.len(),
                "total": out_pts.len(),
            },
            "preview_points": preview_points,
            "preview_removed": preview_removed,
            "points": compat_points,
        })
        .to_string()
    }

    pub fn build_grid_artifact_json(&self, action: &str, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json(action, &e, "map_not_found"),
        };
        if self.store.active_map_id() == id {
            return failure_json(action, &format!("active map conflict: {id}"), "active_map_conflict");
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, action) else {
            return failure_json(action, &format!("map write in progress: {id}"), "build_in_progress");
        };
        let pts = match load_pcd_file(&dir.join("map.pcd")) {
            Ok(p) => p,
            Err(e) => return failure_json(action, &e.message, "map_pcd_unreadable"),
        };
        match build_2d_artifacts(&dir, &pts) {
            Ok(meta) => {
                let epoch = self.store.allocate_content_epoch().unwrap_or(1);
                let _ = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n"));
                json!({
                    "action": action,
                    "success": true,
                    "map_id": id,
                    "content_epoch": epoch,
                    "rows": meta.rows,
                    "cols": meta.cols,
                    "grid_shape": [meta.rows, meta.cols],
                    "resolution": meta.resolution,
                    "origin": [meta.origin_x, meta.origin_y],
                })
                .to_string()
            }
            Err(e) => failure_json(action, &e, "build_failed"),
        }
    }

    pub fn build_octomap_artifact_json(&self, map_id: &str, obj: &Map<String, Value>) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("build_octomap", &e, "map_not_found"),
        };
        if self.store.active_map_id() == id {
            return failure_json(
                "build_octomap",
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            );
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "build-octomap") else {
            return failure_json(
                "build_octomap",
                &format!("map write in progress: {id}"),
                "build_in_progress",
            );
        };
        let pcd_path = dir.join("map.pcd");
        if !pcd_path.is_file() {
            return failure_json(
                "build_octomap",
                &format!("map.pcd is missing for {id}"),
                "missing_map_pcd",
            );
        }
        let pts = match load_pcd_file(&pcd_path) {
            Ok(p) if !p.is_empty() => p,
            Ok(_) => {
                return failure_json(
                    "build_octomap",
                    &format!("map.pcd has no readable points: {id}"),
                    "map_pcd_unreadable",
                )
            }
            Err(e) => return failure_json("build_octomap", &e.message, "map_pcd_unreadable"),
        };
        let prev_meta = fs::read_to_string(dir.join("metadata.json"))
            .ok()
            .and_then(|t| serde_json::from_str::<Value>(&t).ok());
        let prev_str = |key: &str| -> Option<String> {
            prev_meta
                .as_ref()
                .and_then(|m| m.get(key).and_then(Value::as_str))
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
        };
        let opt_str = |primary: &str, bare: &str, default: &str| -> String {
            obj.get(primary)
                .or_else(|| obj.get(bare))
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .or_else(|| prev_str(bare))
                .unwrap_or_else(|| default.to_owned())
        };
        let resolution = obj
            .get("octomap_resolution")
            .or_else(|| obj.get("resolution"))
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(0.1);
        let frame_id = opt_str("octomap_frame_id", "frame_id", "map");
        let source_profile = opt_str("octomap_source_profile", "source_profile", "pcd_native");
        let data_source = opt_str("octomap_data_source", "data_source", &source_profile);
        let slam_source = opt_str("octomap_slam_source", "slam_source", "unknown");
        let localization_source =
            opt_str("octomap_localization_source", "localization_source", &slam_source);
        let mapping_source =
            opt_str("octomap_mapping_source", "mapping_source", "lingtu_maps_pipeline");

        let _ = prewarm_spatial_chunks(&pcd_path, &pts);
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("build_octomap", &e, "io_error"),
        };
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json("build_octomap", &e, "io_error");
        }
        let meta = json!({
            "schema_version": "lingtu.saved_map_artifacts.v1",
            "metadata_state": "ready",
            "invalidated": false,
            "created_at": now_millis().to_string(),
            "map_name": id,
            "map_dir": dir.to_string_lossy(),
            "frame_id": frame_id,
            "resolution": resolution,
            "data_source": data_source,
            "source_profile": source_profile,
            "slam_source": slam_source,
            "localization_source": localization_source,
            "mapping_source": mapping_source,
            "build_mode": "pcd_native",
            "point_count": pts.len(),
            "artifacts": {
                "map_pcd": {
                    "path": "map.pcd",
                    "frame_id": frame_id,
                    "data_source": data_source,
                    "source_profile": source_profile,
                }
            },
            "activation_ready": true,
        });
        if let Err(e) = write_text_atomic(&dir.join("metadata.json"), &format!("{meta}\n")) {
            return failure_json("build_octomap", &e, "io_error");
        }
        let activation = self.store.check_map_activation_unlocked(&id, false);
        json!({
            "action": "build_octomap",
            "success": true,
            "status": "built",
            "mode": "pcd_native",
            "map_id": id,
            "content_epoch": epoch,
            "activation_ready": activation.ok,
            "octomap_result": {
                "success": true,
                "mode": "pcd_native",
                "report": {
                    "resolution": resolution,
                    "frame_id": frame_id,
                    "point_count": pts.len(),
                }
            }
        })
        .to_string()
    }

    pub fn build_navigation_package_json(&self, map_id: &str, obj: &Map<String, Value>) -> String {
        let grid_raw = self.build_grid_artifact_json("build_navigation_package", map_id);
        let grid_val: Value = serde_json::from_str(&grid_raw).unwrap_or(Value::Null);
        if grid_val.get("success").and_then(Value::as_bool) != Some(true) {
            return grid_raw;
        }
        let octo_raw = self.build_octomap_artifact_json(map_id, obj);
        let octo_val: Value = serde_json::from_str(&octo_raw).unwrap_or(Value::Null);
        if octo_val.get("success").and_then(Value::as_bool) != Some(true) {
            return octo_raw;
        }
        json!({
            "action": "build_navigation_package",
            "success": true,
            "mode": "pcd_native",
            "map_id": octo_val["map_id"],
            "content_epoch": octo_val["content_epoch"],
            "activation_ready": octo_val["activation_ready"],
            "grid_shape": grid_val["grid_shape"],
            "resolution": grid_val["resolution"],
            "octomap_result": octo_val["octomap_result"],
        })
        .to_string()
    }

    pub fn build_semantic_artifact_json(&self, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("build_semantic_artifact", &e, "map_not_found"),
        };
        if self.store.active_map_id() == id {
            return failure_json(
                "build_semantic_artifact",
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            );
        }
        let sem_path = dir.join("semantic_map.bin");
        if !is_non_empty_file(&sem_path) {
            return failure_json(
                "build_semantic_artifact",
                "semantic_map.bin not found",
                "missing_semantic_map",
            );
        }
        json!({
            "action": "build_semantic_artifact",
            "success": true,
            "map_id": id,
            "artifact_type": "SEMANTIC",
            "semantic": sem_path.to_string_lossy(),
            "activation_ready": false,
            "activation_ready_reason": "semantic_map.bin is query-only and is not a planning artifact",
        })
        .to_string()
    }

    pub fn get_voxel_edits_json(&self, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("get_voxel_edits", &e, "map_not_found"),
        };
        let path = dir.join("voxel_edits.jsonl");
        let mut edits = Vec::new();
        if let Ok(text) = fs::read_to_string(&path) {
            for line in text.lines() {
                let trimmed = line.trim();
                if trimmed.is_empty() {
                    continue;
                }
                if let Ok(val) = serde_json::from_str::<Value>(trimmed) {
                    edits.push(val);
                }
            }
        }
        let count = edits.len();
        json!({
            "action": "get_voxel_edits",
            "success": true,
            "map_id": id,
            "schema_version": "lingtu.voxel_edits.v1",
            "count": count,
            "edits": edits,
        })
        .to_string()
    }

    pub fn edit_octomap_voxels_json(&self, map_id: &str, obj: &Map<String, Value>) -> String {
        let state = match req_str(obj, "state") {
            Ok(s) if matches!(s, "occupied" | "free" | "preblocked" | "traversable") => s,
            _ => {
                return failure_json(
                    "edit_octomap_voxels",
                    "state must be one of occupied, free, preblocked, traversable",
                    "invalid_request",
                )
            }
        };
        let shape = req_str_or(obj, "shape", "sphere");
        if !matches!(shape, "sphere" | "box") {
            return failure_json(
                "edit_octomap_voxels",
                "shape must be sphere or box",
                "invalid_request",
            );
        }
        let radius_m = req_f64_or(obj, "radius_m", 0.20);
        if !radius_m.is_finite() || radius_m <= 0.0 {
            return failure_json(
                "edit_octomap_voxels",
                "radius_m must be finite and positive",
                "invalid_request",
            );
        }
        let (id, _dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("edit_octomap_voxels", &e, "map_not_found"),
        };
        if self.store.active_map_id() == id {
            return failure_json(
                "edit_octomap_voxels",
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            );
        }
        let _ = state;
        failure_json(
            "edit_octomap_voxels",
            "3D maps are PCD-native; use no-go regions or source edits instead of octomap voxel edits",
            "octomap_missing",
        )
    }
}
