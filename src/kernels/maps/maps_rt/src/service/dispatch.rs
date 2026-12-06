//! Request JSON argument parsing and `rt/maps/query` action dispatcher.

use std::sync::Mutex;

use lingtu_map_core_rs::common::LtMapBounds;
use lingtu_map_core_rs::edit::{
    LtMapEditOperation, LT_MAP_EDIT_ADD_PLANE, LT_MAP_EDIT_AXIS_X, LT_MAP_EDIT_AXIS_Y,
    LT_MAP_EDIT_AXIS_Z, LT_MAP_EDIT_CLUSTERS, LT_MAP_EDIT_DELETE_INSIDE, LT_MAP_EDIT_KEEP_INSIDE,
    LT_MAP_EDIT_PLANE_CROP, LT_MAP_EDIT_RADIUS, LT_MAP_EDIT_STATISTICAL, LT_MAP_EDIT_VOXEL,
};
use lingtu_map_core_rs::no_go::NoGoRegion;
use serde_json::{json, Map, Value};

use crate::save_coord::SaveCoordinator;
use crate::store::ValidationOptions;

use super::*;

pub(super) fn req_str<'a>(obj: &'a Map<String, Value>, key: &str) -> Result<&'a str, String> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("missing or invalid string field: {key}"))
}

pub(super) fn req_str_or<'a>(obj: &'a Map<String, Value>, key: &str, default: &'a str) -> &'a str {
    obj.get(key).and_then(Value::as_str).unwrap_or(default)
}

fn req_bool_or(obj: &Map<String, Value>, key: &str, default: bool) -> bool {
    obj.get(key).and_then(Value::as_bool).unwrap_or(default)
}

fn req_u64_or(obj: &Map<String, Value>, key: &str, default: u64) -> u64 {
    obj.get(key)
        .and_then(|v| {
            v.as_u64()
                .or_else(|| v.as_str().and_then(|s| s.parse().ok()))
        })
        .unwrap_or(default)
}

fn req_f64(obj: &Map<String, Value>, key: &str) -> Result<f64, String> {
    let val = obj
        .get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("missing or invalid number field: {key}"))?;
    if !val.is_finite() {
        return Err(format!("non-finite number field: {key}"));
    }
    Ok(val)
}

pub(super) fn req_f64_or(obj: &Map<String, Value>, key: &str, default: f64) -> f64 {
    obj.get(key)
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite())
        .unwrap_or(default)
}

fn parse_bounds(obj: &Map<String, Value>) -> LtMapBounds {
    if obj.get("has_bounds").is_some() {
        return LtMapBounds {
            enabled: u8::from(req_bool_or(obj, "has_bounds", false)),
            _pad: [0; 7],
            min_x: req_f64_or(obj, "min_x", 0.0),
            min_y: req_f64_or(obj, "min_y", 0.0),
            min_z: req_f64_or(obj, "min_z", 0.0),
            max_x: req_f64_or(obj, "max_x", 0.0),
            max_y: req_f64_or(obj, "max_y", 0.0),
            max_z: req_f64_or(obj, "max_z", 0.0),
        };
    }
    if let Some(b) = obj.get("bounds").and_then(Value::as_object) {
        return LtMapBounds {
            enabled: 1,
            _pad: [0; 7],
            min_x: req_f64_or(b, "min_x", 0.0),
            min_y: req_f64_or(b, "min_y", 0.0),
            min_z: req_f64_or(b, "min_z", 0.0),
            max_x: req_f64_or(b, "max_x", 0.0),
            max_y: req_f64_or(b, "max_y", 0.0),
            max_z: req_f64_or(b, "max_z", 0.0),
        };
    }
    LtMapBounds::default()
}

fn parse_edit_ops(obj: &Map<String, Value>) -> Result<Vec<LtMapEditOperation>, String> {
    let arr = obj
        .get("operations")
        .and_then(Value::as_array)
        .ok_or_else(|| "operations array is required".to_owned())?;
    let mut ops = Vec::with_capacity(arr.len());
    for item in arr {
        let e = item
            .as_object()
            .ok_or_else(|| "each edit operation must be an object".to_owned())?;
        let name = req_str(e, "operation")?;
        let mut op = LtMapEditOperation::default();
        match name {
            "delete_inside" | "keep_inside" | "add_plane" => {
                op.kind = match name {
                    "delete_inside" => LT_MAP_EDIT_DELETE_INSIDE,
                    "keep_inside" => LT_MAP_EDIT_KEEP_INSIDE,
                    _ => LT_MAP_EDIT_ADD_PLANE,
                };
                let b = e
                    .get("bounds")
                    .and_then(Value::as_object)
                    .ok_or_else(|| "bounds object is required".to_owned())?;
                op.bounds = LtMapBounds {
                    enabled: 1,
                    _pad: [0; 7],
                    min_x: req_f64(b, "min_x")?,
                    min_y: req_f64(b, "min_y")?,
                    min_z: req_f64(b, "min_z")?,
                    max_x: req_f64(b, "max_x")?,
                    max_y: req_f64(b, "max_y")?,
                    max_z: req_f64(b, "max_z")?,
                };
                if name == "add_plane" {
                    op.axis = match req_str_or(e, "axis", "z") {
                        "x" => LT_MAP_EDIT_AXIS_X,
                        "y" => LT_MAP_EDIT_AXIS_Y,
                        _ => LT_MAP_EDIT_AXIS_Z,
                    };
                    op.offset = req_f64_or(e, "offset", op.offset);
                    op.spacing = req_f64_or(e, "spacing", op.spacing);
                }
            }
            "voxel" => {
                op.kind = LT_MAP_EDIT_VOXEL;
                op.voxel_size = req_f64_or(e, "voxel_size", op.voxel_size);
            }
            "statistical" => {
                op.kind = LT_MAP_EDIT_STATISTICAL;
                op.neighbors = req_u64_or(e, "neighbors", op.neighbors as u64) as i32;
                op.std_ratio = req_f64_or(e, "std_ratio", op.std_ratio);
            }
            "radius" => {
                op.kind = LT_MAP_EDIT_RADIUS;
                op.radius = req_f64_or(e, "radius", op.radius);
                op.min_points = req_u64_or(e, "min_points", op.min_points as u64) as i32;
            }
            "clusters" => {
                op.kind = LT_MAP_EDIT_CLUSTERS;
                op.radius = req_f64_or(e, "radius", op.radius);
                op.neighbors = req_u64_or(e, "neighbors", op.neighbors as u64) as i32;
                op.min_cluster_points =
                    req_u64_or(e, "min_cluster_points", op.min_cluster_points as u64) as i32;
            }
            "plane_crop" => {
                op.kind = LT_MAP_EDIT_PLANE_CROP;
                op.distance_threshold = req_f64_or(e, "distance_threshold", op.distance_threshold);
                op.margin = req_f64_or(e, "margin", op.margin);
            }
            other => return Err(format!("unknown edit operation: {other}")),
        }
        ops.push(op);
    }
    Ok(ops)
}

enum SaveCoordAccess<'a> {
    Direct(&'a mut SaveCoordinator),
    Shared(&'a Mutex<SaveCoordinator>),
}

impl SaveCoordAccess<'_> {
    fn with_ref<R>(&self, f: impl FnOnce(&SaveCoordinator) -> R) -> R {
        match self {
            Self::Direct(sc) => f(sc),
            Self::Shared(mu) => {
                let guard = mu.lock().unwrap_or_else(|e| e.into_inner());
                f(&guard)
            }
        }
    }

    fn with_mut<R>(&mut self, f: impl FnOnce(&mut SaveCoordinator) -> R) -> R {
        match self {
            Self::Direct(sc) => f(sc),
            Self::Shared(mu) => {
                let mut guard = mu.lock().unwrap_or_else(|e| e.into_inner());
                f(&mut guard)
            }
        }
    }
}

pub fn dispatch_query_json(
    service: &MapsService,
    save_coord: Option<&mut SaveCoordinator>,
    request_json: &str,
    activation_handler: Option<ActivationHandler<'_>>,
) -> String {
    dispatch_query_inner(
        service,
        save_coord.map(SaveCoordAccess::Direct),
        request_json,
        activation_handler,
    )
}

/// Lock-scoped `rt/maps/query` dispatcher for concurrent daemons (`mapd`): acquires the
/// `SaveCoordinator` mutex only for fast SaveMap metadata mutations and offloads heavy
/// commit/reoptimize work onto `SaveCoordinator::drain_pending_commits()`.
pub fn dispatch_query_json_shared(
    service: &MapsService,
    save_coord: Option<&Mutex<SaveCoordinator>>,
    request_json: &str,
    activation_handler: Option<ActivationHandler<'_>>,
) -> String {
    dispatch_query_inner(
        service,
        save_coord.map(SaveCoordAccess::Shared),
        request_json,
        activation_handler,
    )
}

fn dispatch_query_inner(
    service: &MapsService,
    mut save_coord: Option<SaveCoordAccess<'_>>,
    request_json: &str,
    mut activation_handler: Option<ActivationHandler<'_>>,
) -> String {
    if request_json.trim().is_empty() {
        return ping_json();
    }
    let parsed: Value = match serde_json::from_str(request_json) {
        Ok(v) => v,
        Err(_) => return failure_json("service", "request JSON must be an object", "invalid_request"),
    };
    let Some(obj) = parsed.as_object() else {
        return failure_json("service", "request JSON must be an object", "invalid_request");
    };
    let action = match req_str(obj, "action") {
        Ok(a) if !a.is_empty() => a,
        _ => {
            return failure_json(
                "service",
                "missing or invalid string field: action",
                "invalid_request",
            )
        }
    };

    let result: Result<String, (String, String)> = (|| match action {
        "ping" => Ok(ping_json()),
        "list_maps" => Ok(service.list_maps_json()),
        "get_map_types" => Ok(service.get_map_types_json()),
        "get_record" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.get_record_json(map_id))
        }
        "get_active_map" => Ok(service.get_active_map_json()),
        "get_health" => Ok(service.get_health_json(req_str_or(obj, "map_id", ""))),
        "validate_artifacts" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let opts = ValidationOptions {
                require_octomap: req_bool_or(obj, "require_octomap", false),
                require_occupancy: req_bool_or(obj, "require_occupancy", false),
                validate_metadata_identity: true,
                expected_frame_id: req_str_or(obj, "expected_frame_id", "").to_owned(),
                expected_data_source: req_str_or(obj, "expected_data_source", "").to_owned(),
                expected_source_profile: req_str_or(obj, "expected_source_profile", "").to_owned(),
                read_contents: true,
            };
            Ok(service.validate_artifacts_json(map_id, &opts))
        }
        "get_bundle" => {
            let capability = req_str(obj, "capability").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.get_bundle_json(req_str_or(obj, "map_id", ""), capability))
        }
        "get_map_points" => Ok(service.get_map_points_json(
            req_str_or(obj, "map_id", ""),
            req_u64_or(obj, "max_points", 0),
        )),
        "get_surface_map" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.get_surface_map_json(
                map_id,
                req_f64_or(obj, "headroom_m", 0.6),
                req_f64_or(obj, "radius_m", 0.2),
                req_f64_or(obj, "max_hole_area_m2", 0.25),
                req_f64_or(obj, "max_slope", 0.6),
            ))
        }
        "save_map" => {
            let Some(sc) = save_coord.as_mut() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let request_id = req_str(obj, "request_id").map_err(|e| ("invalid_request".into(), e))?;
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let auto_process = req_bool_or(obj, "auto_process", true);
            Ok(sc.with_mut(|c| c.save_map_json(request_id, map_id, auto_process)))
        }
        "process_save_map" => {
            let Some(sc) = save_coord.as_mut() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let job_id = req_str(obj, "job_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(match sc {
                SaveCoordAccess::Direct(c) => c.process_save_map_json(job_id),
                SaveCoordAccess::Shared(mu) => {
                    let mut c = mu.lock().unwrap_or_else(|e| e.into_inner());
                    let (reply, work) = c.start_process_save_map_async(job_id);
                    if let Some(w) = work {
                        c.enqueue_commit_work(w);
                    }
                    reply
                }
            })
        }
        "reoptimize_save_map" => {
            let Some(sc) = save_coord.as_mut() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let job_id = req_str(obj, "job_id").map_err(|e| ("invalid_request".into(), e))?;
            let request_id = req_str(obj, "request_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(match sc {
                SaveCoordAccess::Direct(c) => c.reoptimize_save_map_json(job_id, request_id),
                SaveCoordAccess::Shared(mu) => {
                    let mut c = mu.lock().unwrap_or_else(|e| e.into_inner());
                    let (reply, work) = c.start_reoptimize_save_map_async(job_id, request_id);
                    if let Some(w) = work {
                        c.enqueue_commit_work(w);
                    }
                    reply
                }
            })
        }
        "get_save_map_status" => {
            let Some(sc) = save_coord.as_ref() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let job_id = req_str(obj, "job_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(sc.with_ref(|c| c.get_status_json(job_id)))
        }
        "list_save_map_jobs" | "list_operations" => {
            let Some(sc) = save_coord.as_ref() else {
                return Ok(json!({"action": action, "success": true, "jobs": [], "operations": []}).to_string());
            };
            let limit = req_u64_or(obj, "limit", 100) as usize;
            Ok(sc.with_ref(|c| c.list_jobs_json(action, limit)))
        }
        "cancel_save_map" => {
            let Some(sc) = save_coord.as_mut() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let job_id = req_str(obj, "job_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(sc.with_mut(|c| c.cancel_save_map_json(job_id)))
        }
        "retry_save_map" => {
            let Some(sc) = save_coord.as_mut() else {
                return Err(("internal_error".into(), "SaveMap coordinator is unavailable".into()));
            };
            let job_id = req_str(obj, "job_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(match sc {
                SaveCoordAccess::Direct(c) => c.retry_save_map_json(job_id),
                SaveCoordAccess::Shared(mu) => {
                    let mut c = mu.lock().unwrap_or_else(|e| e.into_inner());
                    let (reply, work) = c.start_retry_save_map_async(job_id);
                    if let Some(w) = work {
                        c.enqueue_commit_work(w);
                    }
                    reply
                }
            })
        }
        "activate_map" => {
            let Some(handler) = activation_handler.as_mut() else {
                return Err((
                    "internal_error".into(),
                    "map activation handler is unavailable".into(),
                ));
            };
            let op = req_str(obj, "operation").map_err(|e| ("invalid_request".into(), e))?;
            let map_id = req_str_or(obj, "map_id", "");
            let caller = req_str_or(obj, "caller", "mode-controller");
            let reason = req_str_or(obj, "reason", "product switch map activation");
            handler(op, map_id, caller, reason).map_err(|e| ("invalid_request".into(), e))
        }
        "create_map" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            match service.store().create_map(map_id) {
                Ok(rec) => Ok(json!({
                    "action": "create_map",
                    "success": true,
                    "message": "created",
                    "record": record_value(&rec, false),
                })
                .to_string()),
                Err(e) => Ok(failure_json("create_map", &e, store_err_reason(&e, "create_failed"))),
            }
        }
        "delete_map" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            match service.store().delete_map(map_id) {
                Ok(()) => Ok(json!({
                    "action": "delete_map",
                    "success": true,
                    "message": "deleted",
                    "map_id": map_id,
                })
                .to_string()),
                Err(e) => Ok(failure_json("delete_map", &e, store_err_reason(&e, "delete_failed"))),
            }
        }
        "rename_map" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let new_id = req_str(obj, "new_map_id").map_err(|e| ("invalid_request".into(), e))?;
            match service.store().rename_map(map_id, new_id) {
                Ok(rec) => Ok(json!({
                    "action": "rename_map",
                    "success": true,
                    "message": "renamed",
                    "record": record_value(&rec, false),
                })
                .to_string()),
                Err(e) => Ok(failure_json("rename_map", &e, store_err_reason(&e, "rename_failed"))),
            }
        }
        "retire_map" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            match service.store().retire_map(map_id) {
                Ok(rec) => Ok(json!({
                    "action": "retire_map",
                    "success": true,
                    "message": "retired",
                    "record": record_value(&rec, false),
                })
                .to_string()),
                Err(e) => Ok(failure_json("retire_map", &e, store_err_reason(&e, "retire_failed"))),
            }
        }
        "get_no_go_regions" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.get_no_go_regions_json(map_id))
        }
        "set_no_go_region" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let region = NoGoRegion {
                id: req_str(obj, "region_id")
                    .map_err(|e| ("invalid_request".into(), e))?
                    .to_owned(),
                min: [
                    req_f64(obj, "min_x").map_err(|e| ("invalid_request".into(), e))?,
                    req_f64(obj, "min_y").map_err(|e| ("invalid_request".into(), e))?,
                    req_f64(obj, "min_z").map_err(|e| ("invalid_request".into(), e))?,
                ],
                max: [
                    req_f64(obj, "max_x").map_err(|e| ("invalid_request".into(), e))?,
                    req_f64(obj, "max_y").map_err(|e| ("invalid_request".into(), e))?,
                    req_f64(obj, "max_z").map_err(|e| ("invalid_request".into(), e))?,
                ],
                label: req_str_or(obj, "region_label", "").to_owned(),
                kind: req_str_or(obj, "region_kind", "no_go").to_owned(),
            };
            let expected_epoch = req_u64_or(obj, "expected_content_epoch", 0);
            Ok(service.set_no_go_region_json(map_id, region, expected_epoch))
        }
        "delete_no_go_region" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let region_id = req_str(obj, "region_id").map_err(|e| ("invalid_request".into(), e))?;
            let expected_epoch = req_u64_or(obj, "expected_content_epoch", 0);
            Ok(service.delete_no_go_region_json(map_id, region_id, expected_epoch))
        }
        "import_pcd" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let source_path =
                req_str(obj, "source_path").map_err(|e| ("invalid_request".into(), e))?;
            let cleanup_ops = if obj.get("operations").is_some_and(|v| !v.is_null()) {
                parse_edit_ops(obj).map_err(|e| ("invalid_operations".into(), e))?
            } else {
                Vec::new()
            };
            Ok(service.import_pcd_json(
                map_id,
                source_path,
                req_f64_or(obj, "voxel_size", 0.0),
                parse_bounds(obj),
                &cleanup_ops,
            ))
        }
        "crop_pcd" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.crop_pcd_json(
                map_id,
                parse_bounds(obj),
                req_bool_or(obj, "invert", false),
                req_f64_or(obj, "voxel_size", 0.0),
            ))
        }
        "preview_source_edits" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let ops = parse_edit_ops(obj).map_err(|e| ("invalid_operations".into(), e))?;
            let expected_epoch = req_u64_or(obj, "expected_source_content_epoch", 0);
            Ok(service.source_edits_json("preview_source_edits", map_id, None, expected_epoch, &ops))
        }
        "save_edited_source" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let new_id = req_str(obj, "new_map_id").map_err(|e| ("invalid_request".into(), e))?;
            let ops = parse_edit_ops(obj).map_err(|e| ("invalid_operations".into(), e))?;
            let expected_epoch = req_u64_or(obj, "expected_source_content_epoch", 0);
            Ok(service.source_edits_json(
                "save_edited_source",
                map_id,
                Some(new_id),
                expected_epoch,
                &ops,
            ))
        }
        "build_occupancy_snapshot" | "build_esdf_artifact" | "build_traversability_artifact" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.build_grid_artifact_json(action, map_id))
        }
        "build_octomap_artifact" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.build_octomap_artifact_json(map_id, obj))
        }
        "build_navigation_package" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.build_navigation_package_json(map_id, obj))
        }
        "build_semantic_artifact" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.build_semantic_artifact_json(map_id))
        }
        "get_voxel_edits" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.get_voxel_edits_json(map_id))
        }
        "edit_octomap_voxels" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.edit_octomap_voxels_json(map_id, obj))
        }
        "list_poi" => Ok(service.list_poi_json(req_str_or(obj, "map_id", ""))),
        "set_poi" => {
            let name = req_str(obj, "name").map_err(|e| ("invalid_request".into(), e))?;
            let x_m = req_f64(obj, "x_m").map_err(|e| ("invalid_request".into(), e))?;
            let y_m = req_f64(obj, "y_m").map_err(|e| ("invalid_request".into(), e))?;
            let z_m = req_f64(obj, "z_m").map_err(|e| ("invalid_request".into(), e))?;
            let yaw_rad = req_f64_or(obj, "yaw_rad", 0.0);
            let has_yaw = req_bool_or(obj, "has_yaw", false);
            let frame_id = req_str_or(obj, "frame_id", "map");
            let tags_json = req_str_or(obj, "tags_json", "{}");
            Ok(service.set_poi_json(
                req_str_or(obj, "map_id", ""),
                name,
                x_m,
                y_m,
                z_m,
                yaw_rad,
                has_yaw,
                frame_id,
                tags_json,
            ))
        }
        "delete_poi" => {
            let name = req_str(obj, "name").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.delete_poi_json(req_str_or(obj, "map_id", ""), name))
        }
        "list_stairs" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.list_stairs_json(map_id))
        }
        "set_stair" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let stair_id = req_str(obj, "stair_id").map_err(|e| ("invalid_request".into(), e))?;
            let annotation_json =
                req_str(obj, "annotation_json").map_err(|e| ("invalid_request".into(), e))?;
            Ok(service.set_stair_json(map_id, stair_id, annotation_json))
        }
        "delete_stair" => {
            let map_id = req_str(obj, "map_id").map_err(|e| ("invalid_request".into(), e))?;
            let stair_id = req_str(obj, "stair_id").map_err(|e| ("invalid_request".into(), e))?;
            let content_epoch = req_u64_or(obj, "content_epoch", 0);
            Ok(service.delete_stair_json(map_id, stair_id, content_epoch))
        }
        "open_artifact" => {
            let map_id = req_str_or(obj, "map_id", "");
            let capability = req_str_or(obj, "capability", "");
            let job_id = req_str_or(obj, "job_id", "");
            Ok(service.open_artifact_json(map_id, capability, job_id))
        }
        other => Err((
            "unknown_action".into(),
            format!("unknown service action: {other}"),
        )),
    })();

    match result {
        Ok(json) => json,
        Err((code, msg)) => failure_json(action, &msg, &code),
    }
}
