//! Pure-Rust Zenoh `Queryable` RPC service (`rt/maps/query`) matching `src/maps/cpp/service.cpp`
//! and `src/maps/cpp/mapd/dispatch.cpp`.

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::common::{parse_json, LtMapBounds, LtMapPointXyz};
use lingtu_map_core_rs::edit::{
    apply_source_edits, LtMapEditOperation, LT_MAP_EDIT_ADD_PLANE, LT_MAP_EDIT_AXIS_X,
    LT_MAP_EDIT_AXIS_Y, LT_MAP_EDIT_AXIS_Z, LT_MAP_EDIT_CLUSTERS, LT_MAP_EDIT_DELETE_INSIDE,
    LT_MAP_EDIT_KEEP_INSIDE, LT_MAP_EDIT_PLANE_CROP, LT_MAP_EDIT_RADIUS, LT_MAP_EDIT_STATISTICAL,
    LT_MAP_EDIT_VOXEL,
};
use lingtu_map_core_rs::glass_barriers::{
    read_glass_barriers_file, serialize_glass_barriers_json_with_frame, GlassBarrierKind,
    GlassBarrierRecord, GLASS_BARRIERS_FILENAME, GLASS_BARRIERS_SCHEMA,
};
use lingtu_map_core_rs::map_audit::{SceneType, MAP_AUDIT_FILENAME};
use lingtu_map_core_rs::no_go::{
    parse_no_go_regions_json_for_frame, serialize_no_go_regions_json_with_frame,
    validate_no_go_polygon, validate_no_go_region, NoGoRegion,
};
use lingtu_map_core_rs::pcd::{
    filter_pcd_points, load_pcd_file, load_pcd_sampled_file, read_pcd_declared_point_count,
    LtMapPcdFilterOptions,
};
use lingtu_map_core_rs::stairs::{
    recognize_stair_geometry, serialize_stair_json, stair_from_json_val,
    LtMapStairRecognitionOptions, StairAnnotation, StairGeometry,
};
use lingtu_map_core_rs::surface::{
    LtMapSurfaceBuildOptions, LtMapSurfacePreviewOptions, SurfaceIndex,
};
use serde_json::{json, Map, Value};

use crate::save_coord::{
    build_2d_artifacts, prewarm_spatial_chunks, write_map_pcd_with_preview,
    write_map_pcd_with_preview_atomic, SaveCoordinator,
};
use crate::store::{
    atomic_commit_dir, copy_preserved_annotations, create_staging_dir, verify_staged_map_artifacts,
    write_text_atomic, ArtifactCheck, MapArtifact, MapLock, MapRecord, MapState, MapStore,
    ValidationOptions,
};

const NO_GO_FILENAME: &str = "no_go.json";
const POI_FILENAME: &str = "pois.tsv";
const STAIR_SCHEMA: &str = "lingtu.stair.v1";
const PREVIEW_MAX_ROWS: usize = 30_000;

const STALE_DERIVED_FILES: &[&str] = &[
    "occupancy.npz",
    "map.pgm",
    "map.yaml",
    "octomap.ot",
    "octomap.bt",
    "voxel_edits.json",
    "voxel_edits.jsonl",
    "point_edits.json",
    "esdf.npz",
    "traversability.npz",
    "semantic_map.bin",
    "terrain_semantics.bin",
    "bbs3d.cache.bin",
];

fn store_err_reason<'a>(err: &str, fallback: &'a str) -> &'a str {
    let lower = err.to_ascii_lowercase();
    if lower.contains("invalid map id") {
        "invalid_map_name"
    } else if lower.contains("active map conflict") {
        "active_map_conflict"
    } else if lower.contains("active map") && (lower.contains("corrupt") || lower.contains("invalid")) {
        "active_map_state_invalid"
    } else if lower.contains("write in progress") {
        "map_write_in_progress"
    } else if lower.contains("target exists") {
        "target_exists"
    } else if lower.contains("map exists") {
        "map_exists"
    } else if lower.contains("not found") {
        "map_not_found"
    } else {
        fallback
    }
}

fn artifact_type_for_file(filename: &str) -> &'static str {
    match filename {
        "map.pcd" => "POINTCLOUD",
        "occupancy.npz" => "OCCUPANCY_2D",
        "octomap.ot" | "octomap.bt" => "OCTOMAP_3D",
        "esdf.npz" => "ESDF",
        "traversability.npz" => "TRAVERSABILITY",
        "semantic_map.bin" => "SEMANTIC",
        "metadata.json" => "MAP_METADATA",
        NO_GO_FILENAME => "NO_GO_REGIONS",
        GLASS_BARRIERS_FILENAME => "GLASS_BARRIERS",
        _ => "ARTIFACT",
    }
}

fn canonical_capability(capability: &str) -> &str {
    match capability {
        "path_planning" | "occupancy" | "occupancy_grid" | "static_2d_occupancy"
        | "portable_2d_occupancy" => "path_planning_2d",
        "global_planning_3d" | "octomap" | "global_3d_occupancy" => "navigation_safety_3d",
        "global_planning_2_5d" | "terrain_reasoning" => "traversability",
        "pcd" | "source_pcd" | "saved_point_cloud" | "point_cloud" => "source_pointcloud",
        "esdf" => "trajectory_optimization",
        "semantic" => "semantic_query",
        other => other,
    }
}

fn find_record_artifact<'a>(record: &'a MapRecord, capability: &str) -> Option<&'a MapArtifact> {
    let lower = capability.trim().to_ascii_lowercase();
    let canon = canonical_capability(&lower);
    record.artifacts.iter().find(|a| {
        a.capability.eq_ignore_ascii_case(canon)
            || a.capability.eq_ignore_ascii_case(&lower)
            || a.name.eq_ignore_ascii_case(&lower)
            || a.artifact_type.upper_name().eq_ignore_ascii_case(&lower)
    })
}

fn now_millis() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}

fn read_built_at_ms(dir: &Path) -> Value {
    let Ok(text) = fs::read_to_string(dir.join("metadata.json")) else {
        return Value::Null;
    };
    let Ok(val) = serde_json::from_str::<Value>(&text) else {
        return Value::Null;
    };
    match val.get("created_at") {
        Some(Value::Number(n)) => Value::Number(n.clone()),
        Some(Value::String(s)) => s
            .trim()
            .parse::<i64>()
            .map(|n| json!(n))
            .unwrap_or(Value::Null),
        _ => Value::Null,
    }
}

fn sample_xyz(pts: &[LtMapPointXyz], limit: usize) -> Vec<[f32; 3]> {
    if pts.len() <= limit || limit == 0 {
        return pts.iter().map(|p| [p.x, p.y, p.z]).collect();
    }
    let stride = pts.len().div_ceil(limit);
    pts.iter()
        .step_by(stride)
        .take(limit)
        .map(|p| [p.x, p.y, p.z])
        .collect()
}

pub type ActivationHandler<'a> =
    &'a mut dyn FnMut(&str, &str, &str, &str) -> Result<String, String>;

fn failure_json(action: &str, message: &str, reason_code: &str) -> String {
    json!({
        "action": action,
        "success": false,
        "reason_code": reason_code,
        "message": message,
    })
    .to_string()
}

pub fn ping_json() -> String {
    r#"{"action":"ping","success":true,"schema_version":"mapd.query.v2"}"#.to_owned()
}

fn is_non_empty_file(path: &Path) -> bool {
    fs::metadata(path)
        .map(|m| m.is_file() && m.len() > 0)
        .unwrap_or(false)
}

fn map_evidence(dir: &Path) -> &'static str {
    let Ok(text) = fs::read_to_string(dir.join("metadata.json")) else {
        return "none";
    };
    let Ok(val) = serde_json::from_str::<Value>(&text) else {
        return "none";
    };
    let Some(octo) = val.get("artifacts").and_then(|a| a.get("octomap")) else {
        return "none";
    };
    if octo.get("evidence_source").and_then(Value::as_str) == Some("saved_rays") {
        "saved_rays"
    } else {
        "preview"
    }
}

fn artifact_value(art: &MapArtifact) -> Value {
    json!({
        "type": art.artifact_type.upper_name(),
        "uri": art.uri,
        "source_map_id": art.source_map_id,
        "generator": art.generator,
        "name": art.name,
        "map_class": art.map_class,
        "capability": art.capability,
        "role": art.role,
        "build_config": {},
    })
}

fn capabilities_list(record: &MapRecord) -> Vec<String> {
    let mut caps = BTreeSet::new();
    for art in &record.artifacts {
        if !art.capability.is_empty() {
            caps.insert(art.capability.to_owned());
        }
    }
    caps.into_iter().collect()
}

fn read_map_audit_value(dir: &Path) -> Option<Value> {
    let path = dir.join(MAP_AUDIT_FILENAME);
    let meta = fs::metadata(&path).ok()?;
    if !meta.is_file() || meta.len() > 1024 * 1024 {
        return None;
    }
    let text = fs::read_to_string(&path).ok()?;
    let val: Value = serde_json::from_str(&text).ok()?;
    val.is_object().then_some(val)
}

fn health_value(record: &MapRecord, activation_ready: bool) -> Value {
    let has_planning = !record.artifacts.is_empty();
    let blockers: Vec<&str> = if has_planning {
        Vec::new()
    } else {
        vec!["no_runtime_planning_artifact"]
    };
    let mut out = json!({
        "schema_version": "map.health.v3",
        "state": "unknown",
        "runtime_health_state": "unknown",
        "activation_ready": activation_ready,
        "blockers": blockers,
    });
    if let Some(audit) = read_map_audit_value(&record.content_dir) {
        if let Some(obj) = out.as_object_mut() {
            obj.insert(
                "audit_status".to_owned(),
                audit.get("status").cloned().unwrap_or(Value::Null),
            );
            obj.insert(
                "audit_label".to_owned(),
                audit.get("label").cloned().unwrap_or(Value::Null),
            );
        }
    }
    out
}

fn record_value(record: &MapRecord, activation_ready: bool) -> Value {
    let artifacts: Vec<Value> = record.artifacts.iter().map(artifact_value).collect();
    let caps = capabilities_list(record);
    json!({
        "schema_version": "map.record",
        "map_id": record.map_id,
        "lineage_id": record.lineage_id,
        "content_epoch": record.content_epoch,
        "state": record.state.as_str(),
        "scope": { "frame_id": record.frame_id },
        "artifacts": artifacts,
        "metadata": {},
        "health": health_value(record, activation_ready),
        "lifecycle": { "state": record.state.as_str() },
        "capabilities": caps,
    })
}

fn check_value(check: &ArtifactCheck) -> Value {
    match &check.path {
        Some(p) => json!({
            "exists": check.exists,
            "format_ok": check.format_ok,
            "path": p.to_string_lossy(),
        }),
        None => json!({
            "exists": false,
            "format_ok": false,
            "path": Value::Null,
        }),
    }
}

#[derive(Clone, PartialEq, Eq)]
struct SurfaceMapCacheKey {
    map_id: String,
    pcd_len: u64,
    pcd_mtime_ns: i128,
    content_epoch: i64,
    headroom_bits: u64,
    radius_bits: u64,
    max_hole_bits: u64,
    max_slope_bits: u64,
}

const SURFACE_MAP_CACHE_CAP: usize = 4;

pub struct MapsService {
    store: MapStore,
    surface_cache: std::sync::Mutex<Vec<(SurfaceMapCacheKey, String)>>,
}

impl MapsService {
    pub fn new(store: MapStore) -> Self {
        Self {
            store,
            surface_cache: std::sync::Mutex::new(Vec::new()),
        }
    }

    pub fn store(&self) -> &MapStore {
        &self.store
    }

    pub fn open_artifact_json(&self, map_id: &str, capability: &str, job_id: &str) -> String {
        let root_canon = match fs::canonicalize(self.store.root_dir()) {
            Ok(p) => p,
            Err(_) => {
                return failure_json("open_artifact", "map store root unavailable", "store_unavailable")
            }
        };
        let is_save_source = !job_id.trim().is_empty();
        let mut resp_map_id: Option<String> = None;
        let mut resp_epoch: Option<i64> = None;
        let mut resp_frame_id: Option<String> = None;
        let mut resp_capability: Option<String> = None;
        let mut resp_job_id: Option<String> = None;

        let target_path = if is_save_source {
            let clean = job_id.trim();
            if clean.contains('/') || clean.contains('\\') || clean.contains("..") {
                return failure_json("open_artifact", "invalid job_id", "invalid_request");
            }
            resp_job_id = Some(clean.to_owned());
            let job_capture = self
                .store
                .root_dir()
                .join(".save_jobs")
                .join(clean)
                .join("capture")
                .join("map.pcd");
            if job_capture.is_file() {
                job_capture
            } else {
                self.store
                    .root_dir()
                    .join(".save_sources")
                    .join(format!("{clean}.pcd"))
            }
        } else {
            let mid = map_id.trim();
            if mid.is_empty() {
                return failure_json("open_artifact", "map_id is required", "invalid_request");
            }
            let Some(record) = self.store.get_map_record(mid) else {
                return failure_json("open_artifact", "map not found", "map_not_found");
            };
            resp_map_id = Some(record.map_id.clone());
            resp_epoch = Some(record.content_epoch);
            resp_frame_id = Some(if record.frame_id.is_empty() {
                "map".to_owned()
            } else {
                record.frame_id.clone()
            });
            let cap = capability.trim().to_ascii_lowercase();
            let resolved_cap = if cap.is_empty() {
                "source_pointcloud"
            } else {
                canonical_capability(&cap)
            };
            resp_capability = Some(resolved_cap.to_owned());
            match resolved_cap {
                "source_pointcloud" => record.content_dir.join("map.pcd"),
                "path_planning_2d" => record.content_dir.join("occupancy.npz"),
                "trajectory_optimization" => record.content_dir.join("esdf.npz"),
                "traversability" => record.content_dir.join("traversability.npz"),
                "navigation_safety_3d" => {
                    let ot = record.content_dir.join("octomap.ot");
                    if ot.is_file() {
                        ot
                    } else {
                        record.content_dir.join("octomap.bt")
                    }
                }
                "semantic_query" => record.content_dir.join("semantic_map.bin"),
                "metadata" | "map_metadata" | "artifact_provenance" => {
                    record.content_dir.join("metadata.json")
                }
                "no_go" | "no_go_regions" => record.content_dir.join(NO_GO_FILENAME),
                "glass" | "glass_barriers" => record.content_dir.join(GLASS_BARRIERS_FILENAME),
                _ => {
                    if let Some(art) = find_record_artifact(&record, &cap) {
                        let p = Path::new(&art.uri);
                        if p.is_absolute() {
                            p.to_path_buf()
                        } else {
                            record.content_dir.join(p)
                        }
                    } else {
                        return failure_json(
                            "open_artifact",
                            &format!("unsupported artifact capability: {capability}"),
                            "artifact_not_found",
                        );
                    }
                }
            }
        };

        let Ok(canon) = fs::canonicalize(&target_path) else {
            let code = if is_save_source {
                "saved_source_missing"
            } else {
                "artifact_not_found"
            };
            return failure_json("open_artifact", "artifact file not found", code);
        };
        if !canon.starts_with(&root_canon) {
            return failure_json("open_artifact", "artifact outside map root", "access_denied");
        }
        let Ok(meta) = fs::metadata(&canon) else {
            return failure_json("open_artifact", "artifact stat failed", "artifact_not_found");
        };
        if !meta.is_file() {
            return failure_json("open_artifact", "artifact is not a regular file", "artifact_not_regular");
        }
        let filename = canon
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("map.pcd");
        let media_type = if filename.ends_with(".json") {
            "application/json"
        } else {
            "application/octet-stream"
        };
        let mut resp = Map::new();
        resp.insert("action".into(), json!("open_artifact"));
        resp.insert("success".into(), json!(true));
        resp.insert("schema_version".into(), json!("mapd.artifact.v1"));
        if let Some(id) = resp_map_id {
            resp.insert("map_id".into(), json!(id));
        }
        if let Some(ep) = resp_epoch {
            resp.insert("content_epoch".into(), json!(ep));
        }
        if let Some(frame) = resp_frame_id {
            resp.insert("frame_id".into(), json!(frame));
        }
        if let Some(cap) = resp_capability {
            resp.insert("capability".into(), json!(cap));
        }
        if let Some(jid) = resp_job_id {
            resp.insert("job_id".into(), json!(jid));
        }
        resp.insert(
            "artifact".into(),
            json!({
                "type": artifact_type_for_file(filename),
                "path": canon.to_string_lossy(),
                "filename": filename,
                "media_type": media_type,
                "size_bytes": meta.len(),
            }),
        );
        Value::Object(resp).to_string()
    }

    pub fn get_bundle_json(&self, map_id: &str, capability: &str) -> String {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("get_map_bundle", "missing map name", "missing_map_name");
        }
        let cap = capability.trim();
        if cap.is_empty() {
            return failure_json("get_map_bundle", "missing capability", "missing_capability");
        }
        let id = match MapStore::normalize_map_id(&resolved) {
            Ok(id) => id,
            Err(e) => return failure_json("get_map_bundle", &e, "invalid_map_name"),
        };
        let Some(record) = self.store.get_map_record(&id) else {
            return failure_json(
                "get_map_bundle",
                &format!("map not found: {id}"),
                "map_not_found",
            );
        };
        let ready = self.store.check_map_activation_unlocked(&id, false).ok;
        let caps = capabilities_list(&record);
        let health = health_value(&record, ready);
        let Some(art) = find_record_artifact(&record, cap) else {
            return json!({
                "action": "get_map_bundle",
                "success": false,
                "schema_version": "map.bundle",
                "reason_code": "missing_capability",
                "map_id": record.map_id,
                "content_epoch": record.content_epoch,
                "state": record.state.as_str(),
                "capability": cap,
                "message": format!("capability unavailable: {cap}"),
                "available_capabilities": caps,
                "health": health,
            })
            .to_string();
        };
        let artifacts: Vec<Value> = record.artifacts.iter().map(artifact_value).collect();
        json!({
            "action": "get_map_bundle",
            "success": true,
            "schema_version": "map.bundle",
            "map_id": record.map_id,
            "content_epoch": record.content_epoch,
            "state": record.state.as_str(),
            "frame_id": record.frame_id,
            "capability": cap,
            "artifact": artifact_value(art),
            "artifacts": artifacts,
            "available_capabilities": caps,
            "health": health,
            "record": record_value(&record, ready),
        })
        .to_string()
    }

    pub fn list_maps_json(&self) -> String {
        if let Err(err) = self.store.validate_active_state() {
            return failure_json("list", &err, "active_map_state_invalid");
        }
        let active = self.store.active_map_id();
        let ids = self.store.list_map_ids();
        let mut maps = Vec::with_capacity(ids.len());

        for id in ids {
            let Some(record) = self.store.get_map_record(&id) else {
                continue;
            };
            let dir = &record.content_dir;
            let pcd_path = dir.join("map.pcd");
            let has_pcd = is_non_empty_file(&pcd_path);
            let has_occupancy = is_non_empty_file(&dir.join("occupancy.npz"));
            let has_octomap = is_non_empty_file(&dir.join("octomap.ot"));
            let has_esdf = is_non_empty_file(&dir.join("esdf.npz"));
            let has_traversability = is_non_empty_file(&dir.join("traversability.npz"));
            let activation = self.store.check_map_activation_unlocked(&id, false);
            let patch_count = fs::read_dir(dir.join("patches"))
                .map(|entries| {
                    entries
                        .flatten()
                        .filter(|e| {
                            e.path().is_file()
                                && e.path().extension().and_then(|s| s.to_str()) == Some("pcd")
                        })
                        .count()
                })
                .unwrap_or(0);
            let size_mb = if has_pcd {
                fs::metadata(&pcd_path)
                    .map(|m| m.len() as f64 / (1024.0 * 1024.0))
                    .unwrap_or(0.0)
            } else {
                0.0
            };
            let audit = read_map_audit_value(dir);
            let health = health_value(&record, activation.ok);
            maps.push(json!({
                "name": id,
                "has_pcd": has_pcd,
                "has_occupancy": has_occupancy,
                "has_octomap": has_octomap,
                "has_esdf": has_esdf,
                "has_traversability": has_traversability,
                "can_activate": activation.ok,
                "activation_blockers": activation.blockers,
                "map_evidence": map_evidence(dir),
                "is_active": record.state == MapState::Active,
                "size_mb": size_mb,
                "patch_count": patch_count,
                "audit": audit.unwrap_or(Value::Null),
                "health": health,
                "record": record_value(&record, activation.ok),
                "state": record.state.as_str(),
            }));
        }

        json!({
            "action": "list",
            "success": true,
            "maps": maps,
            "active": active,
        })
        .to_string()
    }

    pub fn get_map_types_json(&self) -> String {
        let states = json!([
            "EMPTY", "CREATED", "BUILDING", "READY", "ACTIVE", "STALE", "FAILED", "RETIRED"
        ]);
        let classes = json!([
            "saved_point_cloud",
            "static_2d_occupancy",
            "portable_2d_occupancy",
            "global_3d_occupancy",
            "esdf",
            "traversability",
            "semantic",
            "map_metadata"
        ]);
        let artifacts = json!({
            "map_pcd": {"filename":"map.pcd","map_class":"saved_point_cloud","role":"saved_map_source","type":"POINTCLOUD","capability":"source_pointcloud"},
            "occupancy_grid": {"filename":"occupancy.npz","map_class":"static_2d_occupancy","role":"static_grid_helper","type":"OCCUPANCY_2D","capability":"path_planning_2d"},
            "octomap": {"filename":"octomap.ot","map_class":"global_3d_occupancy","role":"octoplanner3d_global_planning","type":"OCTOMAP_3D","capability":"navigation_safety_3d"},
            "metadata": {"filename":"metadata.json","map_class":"map_metadata","role":"artifact_provenance","type":"MAP_METADATA","capability":"artifact_provenance"},
            "esdf": {"filename":"esdf.npz","map_class":"esdf","role":"future_local_planner_constraint","type":"ESDF","capability":"trajectory_optimization"},
            "traversability": {"filename":"traversability.npz","map_class":"traversability","role":"navigation_cost_layer","type":"TRAVERSABILITY","capability":"traversability"},
            "semantic": {"filename":"semantic_map.bin","map_class":"semantic","role":"semantic_query","type":"SEMANTIC","capability":"semantic_query"}
        });
        let capabilities = json!({
            "artifact_provenance": "MAP_METADATA",
            "global_planning_2_5d": "TRAVERSABILITY",
            "global_planning_3d": "OCTOMAP_3D",
            "navigation_safety_3d": "OCTOMAP_3D",
            "path_planning": "OCCUPANCY_2D",
            "path_planning_2d": "OCCUPANCY_2D",
            "semantic_query": "SEMANTIC",
            "source_pointcloud": "POINTCLOUD",
            "terrain_reasoning": "TRAVERSABILITY",
            "trajectory_optimization": "ESDF",
            "traversability": "TRAVERSABILITY"
        });
        let aliases = json!({"occupancy": "occupancy_grid"});
        let builders = json!({
            "occupancy_grid": {"native": true, "algorithm": "pcd_projection_snapshot"},
            "esdf": {"native": true, "algorithm": "distance_transform_from_occupancy"},
            "traversability": {"native": true, "algorithm": "cost_from_occupancy_esdf"},
        });
        let catalog = json!({
            "schema_version": "map.types",
            "record_schema_version": "map.record",
            "bundle_schema_version": "map.bundle",
            "states": states,
            "classes": classes,
            "artifacts": artifacts,
            "aliases": aliases,
            "capabilities": capabilities,
            "builders": builders,
        });
        json!({
            "action": "get_map_types",
            "success": true,
            "schema_version": "map.types",
            "record_schema_version": "map.record",
            "bundle_schema_version": "map.bundle",
            "catalog": catalog,
            "states": states,
            "classes": classes,
            "artifacts": artifacts,
            "aliases": aliases,
            "capabilities": capabilities,
            "builders": builders,
        })
        .to_string()
    }

    pub fn get_record_json(&self, map_id: &str) -> String {
        if let Err(err) = self.store.validate_active_state() {
            return failure_json("get_record", &err, "active_map_state_invalid");
        }
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("get_record", &e, "invalid_map_name"),
        };
        let Some(record) = self.store.get_map_record(&id) else {
            return failure_json("get_record", &format!("map not found: {id}"), "map_not_found");
        };
        let ready = self.store.check_map_activation_unlocked(&id, false).ok;
        json!({
            "action": "get_record",
            "success": true,
            "record": record_value(&record, ready),
        })
        .to_string()
    }

    pub fn get_active_map_json(&self) -> String {
        if let Err(err) = self.store.validate_active_state() {
            return failure_json("get_active", &err, "active_map_state_invalid");
        }
        let active = self.store.active_map_id();
        if active.is_empty() {
            return failure_json("get_active", "no active map", "map_not_found");
        }
        let Some(record) = self.store.get_map_record(&active) else {
            return failure_json(
                "get_active",
                &format!("active map not found: {active}"),
                "map_not_found",
            );
        };
        let dir = &record.content_dir;
        let existing_path = |name: &str| -> Value {
            let p = dir.join(name);
            if p.is_file() {
                Value::String(p.to_string_lossy().into_owned())
            } else {
                Value::Null
            }
        };
        let ready = self.store.check_map_activation_unlocked(&active, false).ok;
        let audit = read_map_audit_value(dir);
        let health = health_value(&record, ready);
        json!({
            "action": "get_active",
            "success": true,
            "active": active,
            "artifacts": {
                "map_pcd": existing_path("map.pcd"),
                "occupancy": existing_path("occupancy.npz"),
                "occupancy_grid": existing_path("occupancy.npz"),
                "octomap": existing_path("octomap.ot"),
                "esdf": existing_path("esdf.npz"),
                "traversability": existing_path("traversability.npz"),
                "metadata": existing_path("metadata.json"),
            },
            "audit": audit.unwrap_or(Value::Null),
            "health": health,
            "record": record_value(&record, ready),
        })
        .to_string()
    }

    pub fn get_health_json(&self, map_id: &str) -> String {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("get_health", "missing map name", "missing_map_name");
        }
        let Some(record) = self.store.get_map_record(&resolved) else {
            return failure_json(
                "get_health",
                &format!("map not found: {resolved}"),
                "map_not_found",
            );
        };
        let ready = self.store.check_map_activation_unlocked(&resolved, false).ok;
        json!({
            "action": "get_health",
            "success": true,
            "map_id": resolved,
            "health": health_value(&record, ready),
        })
        .to_string()
    }

    pub fn validate_artifacts_json(&self, map_id: &str, opts: &ValidationOptions) -> String {
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("validate_artifacts", &e, "invalid_map_name"),
        };
        let gate = self.store.validate_artifacts(&id, opts);
        if !gate.map_found {
            return failure_json(
                "validate_artifacts",
                &format!("map not found: {id}"),
                "map_not_found",
            );
        }
        let mut req_arts = vec!["map_pcd"];
        if opts.require_octomap {
            req_arts.push("octomap");
        }
        if opts.require_occupancy {
            req_arts.push("occupancy_grid");
        }
        json!({
            "action": "validate_artifacts",
            "success": true,
            "map_id": id,
            "gate": {
                "schema_version": "lingtu.saved_map_artifacts.gate.v2",
                "ok": gate.ok,
                "checked_frame_id": gate.checked_frame_id,
                "expected_frame_id": gate.expected_frame_id,
                "metadata_ok": gate.metadata_ok,
                "checked_required_artifacts": req_arts,
                "checked_allowed_frame_ids": ["map", "odom"],
                "checked_expected": {
                    "data_source": opts.expected_data_source,
                    "source_profile": opts.expected_source_profile,
                    "frame_id": opts.expected_frame_id,
                },
                "metadata": { "exists": gate.metadata_ok },
                "metadata_validation": {
                    "ok": gate.metadata_identity_ok,
                    "checked_data_source": gate.checked_data_source,
                    "checked_source_profile": gate.checked_source_profile,
                    "blockers": gate.metadata_blockers,
                },
                "artifacts": {
                    "map_pcd": check_value(&gate.map_pcd),
                    "octomap": check_value(&gate.octomap),
                    "occupancy_grid": check_value(&gate.occupancy_grid),
                },
                "blockers": gate.blockers,
            }
        })
        .to_string()
    }

    pub fn get_map_points_json(&self, map_id: &str, max_points: u64) -> String {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("get_map_points", "missing map name", "missing_map_name");
        }
        let id = match MapStore::normalize_map_id(&resolved) {
            Ok(id) => id,
            Err(e) => return failure_json("get_map_points", &e, "invalid_map_name"),
        };
        let Some(record) = self.store.get_map_record(&id) else {
            return failure_json(
                "get_map_points",
                &format!("map not found: {id}"),
                "map_not_found",
            );
        };
        let pcd_path = record.content_dir.join("map.pcd");
        if !pcd_path.is_file() {
            return failure_json(
                "get_map_points",
                &format!("map.pcd not found: {}", pcd_path.display()),
                "map_pcd_not_found",
            );
        }
        let preview_path = record.content_dir.join("preview.pcd");
        let (loaded, total, stride) = if preview_path.is_file() {
            match load_pcd_sampled_file(&preview_path, max_points) {
                Ok(preview) => {
                    let source_count = read_pcd_declared_point_count(&pcd_path).unwrap_or(0);
                    let total = source_count.max(preview.total_points);
                    let emitted = preview.points.len() as u64;
                    let stride = if total <= emitted || emitted == 0 {
                        1
                    } else {
                        total.div_ceil(emitted)
                    };
                    (preview, total, stride)
                }
                Err(_) => match load_pcd_sampled_file(&pcd_path, max_points) {
                    Ok(s) => {
                        let t = s.total_points;
                        let st = s.stride;
                        (s, t, st)
                    }
                    Err(e) => {
                        return failure_json("get_map_points", &e.message, "map_pcd_unreadable")
                    }
                },
            }
        } else {
            match load_pcd_sampled_file(&pcd_path, max_points) {
                Ok(s) => {
                    let t = s.total_points;
                    let st = s.stride;
                    (s, t, st)
                }
                Err(e) => {
                    return failure_json("get_map_points", &e.message, "map_pcd_unreadable")
                }
            }
        };

        let points: Vec<[f32; 3]> = loaded.points.iter().map(|p| [p.x, p.y, p.z]).collect();
        let built_at_ms = read_built_at_ms(&record.content_dir);
        json!({
            "action": "get_map_points",
            "success": true,
            "map_id": id,
            "content_epoch": record.content_epoch,
            "built_at_ms": built_at_ms,
            "frame_id": record.frame_id,
            "pcd": pcd_path.to_string_lossy(),
            "point_count": total,
            "returned": points.len(),
            "stride": stride,
            "points": points,
        })
        .to_string()
    }

    pub fn get_surface_map_json(
        &self,
        map_id: &str,
        headroom_m: f64,
        radius_m: f64,
        max_hole_area_m2: f64,
        max_slope: f64,
    ) -> String {
        if !headroom_m.is_finite()
            || headroom_m <= 0.0
            || !radius_m.is_finite()
            || radius_m < 0.0
            || !max_hole_area_m2.is_finite()
            || max_hole_area_m2 < 0.0
            || !max_slope.is_finite()
            || max_slope < 0.0
        {
            return failure_json(
                "get_surface_map",
                "surface map options must be finite and non-negative (headroom_m > 0)",
                "invalid_surface_options",
            );
        }
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("get_surface_map", &e, "map_not_found"),
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("get_surface_map", &format!("map not found: {id}"), "map_not_found");
        };
        let pcd_path = dir.join("map.pcd");
        let pcd_meta = fs::metadata(&pcd_path).ok();
        let cache_key = pcd_meta.map(|m| {
            let mtime_ns = m
                .modified()
                .ok()
                .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                .map(|d| d.as_nanos() as i128)
                .unwrap_or(0);
            SurfaceMapCacheKey {
                map_id: id.clone(),
                pcd_len: m.len(),
                pcd_mtime_ns: mtime_ns,
                content_epoch: rec.content_epoch,
                headroom_bits: headroom_m.to_bits(),
                radius_bits: radius_m.to_bits(),
                max_hole_bits: max_hole_area_m2.to_bits(),
                max_slope_bits: max_slope.to_bits(),
            }
        });
        if let Some(ref key) = cache_key {
            if let Ok(guard) = self.surface_cache.lock() {
                if let Some((_, cached)) = guard.iter().find(|(k, _)| k == key) {
                    return cached.clone();
                }
            }
        }
        let pts = match load_pcd_file(&pcd_path) {
            Ok(p) => p,
            Err(e) => return failure_json("get_surface_map", &e.message, "map_pcd_unreadable"),
        };
        let build_opts = LtMapSurfaceBuildOptions {
            resolution: 0.1,
            headroom: headroom_m,
            radius: radius_m,
            max_hole_area_m2,
            max_slope,
        };
        let idx = match SurfaceIndex::build_from_points(&pts, &build_opts) {
            Ok(i) => i,
            Err(e) => return failure_json("get_surface_map", &e.message, "surface_build_failed"),
        };
        let preview_opts = LtMapSurfacePreviewOptions {
            headroom_m,
            radius_m,
            max_hole_area_m2,
            max_slope,
            content_epoch: rec.content_epoch,
            max_points: 30_000,
        };
        let frame = if rec.frame_id.is_empty() {
            "map"
        } else {
            rec.frame_id.as_str()
        };
        match idx.preview_json(&id, "pcd", frame, &preview_opts) {
            Ok(j) => {
                if let Some(key) = cache_key {
                    if let Ok(mut guard) = self.surface_cache.lock() {
                        guard.retain(|(k, _)| k != &key);
                        if guard.len() >= SURFACE_MAP_CACHE_CAP {
                            guard.remove(0);
                        }
                        guard.push((key, j.clone()));
                    }
                }
                j
            }
            Err(e) => failure_json("get_surface_map", &e.message, "surface_preview_failed"),
        }
    }

    pub fn get_no_go_regions_json(&self, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("get_no_go_regions", &e, "map_not_found"),
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("get_no_go_regions", &format!("map not found: {id}"), "map_not_found");
        };
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        let path = dir.join(NO_GO_FILENAME);
        let regions = match read_no_go_regions(&path, frame_id) {
            Ok(r) => r,
            Err((code, msg)) => return failure_json("get_no_go_regions", &msg, code),
        };
        let serialized = serialize_no_go_regions_json_with_frame(&regions, frame_id);
        let doc: Value =
            serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"regions": []}));
        json!({
            "action": "get_no_go_regions",
            "success": true,
            "schema": "lingtu.no_go.v1",
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": rec.content_epoch,
            "regions": doc["regions"],
        })
        .to_string()
    }

    fn mutate_no_go_regions(
        &self,
        action: &str,
        lock_tag: &str,
        map_id: &str,
        expected_content_epoch: u64,
        epoch_mismatch_msg: &str,
        mutate: impl FnOnce(&mut Vec<NoGoRegion>) -> Result<Option<(&'static str, Value)>, (&'static str, &'static str)>,
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json(action, &e, "map_not_found"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, lock_tag) else {
            return failure_json(
                action,
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json(action, &format!("map not found: {id}"), "map_not_found");
        };
        if expected_content_epoch > 0 && expected_content_epoch != rec.content_epoch as u64 {
            return json!({
                "action": action,
                "success": false,
                "message": epoch_mismatch_msg,
                "reason_code": "source_epoch_mismatch",
                "content_epoch": rec.content_epoch,
            })
            .to_string();
        }
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        let path = dir.join(NO_GO_FILENAME);
        let mut regions = match read_no_go_regions(&path, frame_id) {
            Ok(r) => r,
            Err((code, msg)) => return failure_json(action, &msg, code),
        };
        let extra = match mutate(&mut regions) {
            Ok(v) => v,
            Err((code, msg)) => return failure_json(action, msg, code),
        };
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json(action, &e, "io_error"),
        };
        let serialized = serialize_no_go_regions_json_with_frame(&regions, frame_id);
        if let Err(e) = write_text_atomic(&path, &serialized) {
            return failure_json(action, &e, "io_error");
        }
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json(action, &e, "io_error");
        }
        let doc: Value = serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"regions": []}));
        let mut resp = json!({
            "action": action,
            "success": true,
            "schema": "lingtu.no_go.v1",
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": epoch,
            "regions": doc["regions"],
        });
        if let Some((extra_key, extra_val)) = extra {
            resp[extra_key] = extra_val;
            resp["message"] = json!("deleted");
        }
        resp.to_string()
    }

    pub fn set_no_go_region_json(
        &self,
        map_id: &str,
        region: NoGoRegion,
        expected_content_epoch: u64,
    ) -> String {
        if let Err(e) = validate_no_go_region(
            &region.id,
            &region.label,
            &region.kind,
            region.min,
            region.max,
        )
        .and_then(|()| validate_no_go_polygon(&region.polygon))
        {
            return failure_json("set_no_go_region", &e.message, "invalid_request");
        }
        self.mutate_no_go_regions(
            "set_no_go_region",
            "set-no-go",
            map_id,
            expected_content_epoch,
            "map content epoch mismatch; reload before saving",
            move |regions| {
                regions.retain(|r| r.id != region.id);
                regions.push(region);
                Ok(None)
            },
        )
    }

    pub fn delete_no_go_region_json(
        &self,
        map_id: &str,
        region_id: &str,
        expected_content_epoch: u64,
    ) -> String {
        self.mutate_no_go_regions(
            "delete_no_go_region",
            "delete-no-go",
            map_id,
            expected_content_epoch,
            "map content epoch mismatch; reload before deleting",
            |regions| {
                let before = regions.len();
                regions.retain(|r| r.id != region_id);
                if regions.len() == before {
                    return Err(("region_not_found", "region not found"));
                }
                Ok(Some(("region_id", json!(region_id))))
            },
        )
    }

    pub fn get_glass_barriers_json(&self, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("get_glass_barriers", &e, "map_not_found"),
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("get_glass_barriers", &format!("map not found: {id}"), "map_not_found");
        };
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        let path = dir.join(GLASS_BARRIERS_FILENAME);
        let barriers = match read_glass_barriers_file(&path, frame_id) {
            Ok(Some(b)) => b,
            Ok(None) => Vec::new(),
            Err(msg) => return failure_json("get_glass_barriers", &msg, "glass_store_corrupt"),
        };
        let serialized = serialize_glass_barriers_json_with_frame(&barriers, frame_id);
        let doc: Value =
            serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"barriers": []}));
        json!({
            "action": "get_glass_barriers",
            "success": true,
            "schema": GLASS_BARRIERS_SCHEMA,
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": rec.content_epoch,
            "barriers": doc["barriers"],
        })
        .to_string()
    }

    fn mutate_glass_barriers(
        &self,
        action: &str,
        lock_tag: &str,
        map_id: &str,
        expected_content_epoch: u64,
        epoch_mismatch_msg: &str,
        mutate: impl FnOnce(
            &mut Vec<GlassBarrierRecord>,
        ) -> Result<Option<(&'static str, Value)>, (&'static str, &'static str)>,
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json(action, &e, "map_not_found"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, lock_tag) else {
            return failure_json(
                action,
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json(action, &format!("map not found: {id}"), "map_not_found");
        };
        if expected_content_epoch > 0 && expected_content_epoch != rec.content_epoch as u64 {
            return json!({
                "action": action,
                "success": false,
                "message": epoch_mismatch_msg,
                "reason_code": "source_epoch_mismatch",
                "content_epoch": rec.content_epoch,
            })
            .to_string();
        }
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        let path = dir.join(GLASS_BARRIERS_FILENAME);
        let mut barriers = match read_glass_barriers_file(&path, frame_id) {
            Ok(Some(b)) => b,
            Ok(None) => Vec::new(),
            Err(msg) => return failure_json(action, &msg, "glass_store_corrupt"),
        };
        let extra = match mutate(&mut barriers) {
            Ok(v) => v,
            Err((code, msg)) => return failure_json(action, msg, code),
        };
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json(action, &e, "io_error"),
        };
        let serialized = serialize_glass_barriers_json_with_frame(&barriers, frame_id);
        if let Err(e) = write_text_atomic(&path, &serialized) {
            return failure_json(action, &e, "io_error");
        }
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json(action, &e, "io_error");
        }
        let doc: Value =
            serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"barriers": []}));
        let mut resp = json!({
            "action": action,
            "success": true,
            "schema": GLASS_BARRIERS_SCHEMA,
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": epoch,
            "barriers": doc["barriers"],
        });
        if let Some((extra_key, extra_val)) = extra {
            resp[extra_key] = extra_val;
            resp["message"] = json!("deleted");
        }
        resp.to_string()
    }

    pub fn set_glass_barrier_json(
        &self,
        map_id: &str,
        barrier: GlassBarrierRecord,
        expected_content_epoch: u64,
    ) -> String {
        if barrier.id.trim().is_empty()
            || barrier.id.len() > 128
            || !barrier
                .id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return failure_json("set_glass_barrier", "invalid barrier id", "invalid_request");
        }
        if barrier.footprint_polygon(0.08).is_none() {
            return failure_json(
                "set_glass_barrier",
                "barrier requires finite endpoints >= 0.25 m and z_max > z_min",
                "invalid_request",
            );
        }
        self.mutate_glass_barriers(
            "set_glass_barrier",
            "set-glass",
            map_id,
            expected_content_epoch,
            "map content epoch mismatch; reload before saving",
            move |barriers| {
                barriers.retain(|b| b.id != barrier.id);
                barriers.push(barrier);
                Ok(None)
            },
        )
    }

    pub fn delete_glass_barrier_json(
        &self,
        map_id: &str,
        barrier_id: &str,
        expected_content_epoch: u64,
    ) -> String {
        self.mutate_glass_barriers(
            "delete_glass_barrier",
            "delete-glass",
            map_id,
            expected_content_epoch,
            "map content epoch mismatch; reload before deleting",
            |barriers| {
                let before = barriers.len();
                barriers.retain(|b| b.id != barrier_id);
                if barriers.len() == before {
                    return Err(("barrier_not_found", "glass barrier not found"));
                }
                Ok(Some(("barrier_id", json!(barrier_id))))
            },
        )
    }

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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "import-pcd") else {
            return failure_json(
                "import_pcd",
                &format!("map write in progress: {id}"),
                "build_in_progress",
            );
        };
        if let Err(resp) = self.ensure_not_active("import_pcd", &id) {
            return resp;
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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "crop-pcd") else {
            return failure_json("crop_pcd", &format!("map write in progress: {id}"), "build_in_progress");
        };
        if let Err(resp) = self.ensure_not_active("crop_pcd", &id) {
            return resp;
        }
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
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("crop_pcd", &e, "io_error"),
        };
        if let Err(e) = write_map_pcd_with_preview_atomic(&dir, &filtered) {
            return failure_json("crop_pcd", &e, "io_error");
        }
        let _ = prewarm_spatial_chunks(&pcd_path, &filtered);
        for stale in STALE_DERIVED_FILES {
            let _ = fs::remove_file(dir.join(stale));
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
        if let Err(e) = write_text_atomic(&dir.join("metadata.json"), &format!("{meta}\n")) {
            return failure_json("crop_pcd", &e, "io_error");
        }
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json("crop_pcd", &e, "io_error");
        }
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
        let _src_lock = if new_map_id.is_some() {
            match MapLock::try_acquire(self.store.root_dir(), &id, action) {
                Some(l) => Some(l),
                None => {
                    return failure_json(
                        action,
                        &format!("map write in progress: {id}"),
                        "build_in_progress",
                    )
                }
            }
        } else {
            None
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
            if let Err(e) = build_2d_artifacts(&staging_dir, &out_pts) {
                return failure_json(
                    action,
                    &format!("failed to build 2D artifacts: {e}"),
                    "build_failed",
                );
            }
            for ann_name in [NO_GO_FILENAME, GLASS_BARRIERS_FILENAME] {
                let src_ann = dir.join(ann_name);
                if src_ann.is_file() {
                    if let Err(e) = fs::copy(&src_ann, staging_dir.join(ann_name)) {
                        return failure_json(action, &e.to_string(), "io_error");
                    }
                }
            }
            // Source edits preserve the source map frame; copy non-empty trajectory files
            // so edited maps retain the walked ground prior for downstream 3D MLS planning.
            for traj_name in ["poses.txt", "trajectory.txt"] {
                let src_traj = dir.join(traj_name);
                if fs::metadata(&src_traj).is_ok_and(|m| m.is_file() && m.len() > 0) {
                    if let Err(e) = fs::copy(&src_traj, staging_dir.join(traj_name)) {
                        return failure_json(action, &e.to_string(), "io_error");
                    }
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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, action) else {
            return failure_json(action, &format!("map write in progress: {id}"), "build_in_progress");
        };
        if let Err(resp) = self.ensure_not_active(action, &id) {
            return resp;
        }
        let pts = match load_pcd_file(&dir.join("map.pcd")) {
            Ok(p) => p,
            Err(e) => return failure_json(action, &e.message, "map_pcd_unreadable"),
        };
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json(action, &e, "io_error"),
        };
        match build_2d_artifacts(&dir, &pts) {
            Ok(meta) => {
                if let Err(e) =
                    write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n"))
                {
                    return failure_json(action, &e, "io_error");
                }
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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "build-octomap") else {
            return failure_json(
                "build_octomap",
                &format!("map write in progress: {id}"),
                "build_in_progress",
            );
        };
        if let Err(resp) = self.ensure_not_active("build_octomap", &id) {
            return resp;
        }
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

        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("build_octomap", &e, "io_error"),
        };
        let _ = prewarm_spatial_chunks(&pcd_path, &pts);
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

    fn ensure_not_active(&self, action: &str, id: &str) -> Result<(), String> {
        match self.store.read_active_map_id_strict() {
            Ok(active) if active == id => Err(failure_json(
                action,
                &format!("active map conflict: {id}"),
                "active_map_conflict",
            )),
            Ok(_) => Ok(()),
            Err(err) => Err(failure_json(action, &err, "active_map_state_invalid")),
        }
    }

    fn resolve_map_dir(&self, map_id: &str) -> Result<(String, std::path::PathBuf), String> {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return Err("missing map name".into());
        }
        let id = MapStore::normalize_map_id(&resolved)?;
        let dir = self.store.map_path(&id)?;
        if !dir.is_dir() {
            return Err(format!("map not found: {id}"));
        }
        Ok((id, dir))
    }

    fn resolve_poi_map_id(&self, action: &str, map_id: &str) -> Result<String, String> {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return Err(failure_json(action, "missing map name", "missing_map_name"));
        }
        MapStore::normalize_map_id(&resolved)
            .map_err(|e| failure_json(action, &e, "invalid_map_name"))
    }

    pub fn list_poi_json(&self, map_id: &str) -> String {
        let id = match self.resolve_poi_map_id("poi_list", map_id) {
            Ok(id) => id,
            Err(resp) => return resp,
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("poi_list", &format!("map not found: {id}"), "map_not_found");
        };
        let lines = match read_poi_lines(&rec.content_dir.join(POI_FILENAME)) {
            Ok(l) => l,
            Err(e) => return failure_json("poi_list", &e, "poi_store_corrupt"),
        };
        let mut pois = Map::new();
        for line in &lines {
            let fields = split_poi_line(line);
            if is_stair_fields(&fields) {
                continue;
            }
            let x: f64 = fields[2].parse().unwrap_or(0.0);
            let y: f64 = fields[3].parse().unwrap_or(0.0);
            let z: f64 = fields[4].parse().unwrap_or(0.0);
            let has_yaw = fields[5] == "1";
            let yaw: f64 = fields[6].parse().unwrap_or(0.0);
            let tags: Value = serde_json::from_str(fields[7]).unwrap_or_else(|_| json!({}));
            pois.insert(
                fields[0].to_owned(),
                json!({
                    "frame_id": fields[1],
                    "x": x,
                    "y": y,
                    "z": z,
                    "yaw": if has_yaw { json!(yaw) } else { Value::Null },
                    "tags": tags,
                }),
            );
        }
        json!({
            "action": "poi_list",
            "success": true,
            "schema_version": "map.poi.v1",
            "map_id": id,
            "pois": Value::Object(pois),
        })
        .to_string()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_poi_json(
        &self,
        map_id: &str,
        name: &str,
        x_m: f64,
        y_m: f64,
        z_m: f64,
        yaw_rad: f64,
        has_yaw: bool,
        frame_id: &str,
        tags_json: &str,
    ) -> String {
        let id = match self.resolve_poi_map_id("poi_set", map_id) {
            Ok(id) => id,
            Err(resp) => return resp,
        };
        if name.is_empty()
            || !safe_tsv_field(name)
            || !safe_tsv_field(frame_id)
            || !safe_tsv_field(tags_json)
            || !x_m.is_finite()
            || !y_m.is_finite()
            || !z_m.is_finite()
            || (has_yaw && !yaw_rad.is_finite())
        {
            return failure_json("poi_set", "invalid POI field", "invalid_poi");
        }
        let tags_trimmed = tags_json.trim();
        let tags_val: Value = if tags_trimmed.is_empty() {
            json!({})
        } else {
            match serde_json::from_str(tags_trimmed) {
                Ok(v @ Value::Object(_)) => v,
                _ => {
                    return failure_json(
                        "poi_set",
                        "POI tags must be a valid JSON object",
                        "invalid_poi",
                    )
                }
            }
        };
        let normalized_tags = tags_val.to_string();
        if !safe_tsv_field(&normalized_tags) {
            return failure_json("poi_set", "invalid POI tags", "invalid_poi");
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "poi-set") else {
            return failure_json(
                "poi_set",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("poi_set", &format!("map not found: {id}"), "map_not_found");
        };
        let poi_path = rec.content_dir.join(POI_FILENAME);
        let lines = match read_poi_lines(&poi_path) {
            Ok(l) => l,
            Err(e) => return failure_json("poi_set", &e, "poi_store_corrupt"),
        };
        let mut kept = Vec::with_capacity(lines.len() + 1);
        for line in lines {
            let fields = split_poi_line(&line);
            if fields[0] == name && is_stair_fields(&fields) {
                return failure_json(
                    "poi_set",
                    "name belongs to a stair annotation",
                    "poi_name_conflict",
                );
            }
            if fields[0] != name {
                kept.push(line);
            }
        }
        let frame = if frame_id.is_empty() { "map" } else { frame_id };
        let yaw_val = if has_yaw { yaw_rad } else { 0.0 };
        kept.push(format!(
            "{name}\t{frame}\t{x_m}\t{y_m}\t{z_m}\t{}\t{yaw_val}\t{normalized_tags}",
            u8::from(has_yaw)
        ));
        if let Err(e) = write_poi_lines(&poi_path, &kept) {
            return failure_json("poi_set", &e, "poi_store_write_failed");
        }
        json!({
            "action": "poi_set",
            "success": true,
            "schema_version": "map.poi.v1",
            "map_id": id,
            "name": name,
            "poi": {
                "name": name,
                "frame_id": frame,
                "x": x_m,
                "y": y_m,
                "z": z_m,
                "yaw": if has_yaw { json!(yaw_rad) } else { Value::Null },
                "tags": tags_val,
            }
        })
        .to_string()
    }

    pub fn delete_poi_json(&self, map_id: &str, name: &str) -> String {
        let id = match self.resolve_poi_map_id("poi_delete", map_id) {
            Ok(id) => id,
            Err(resp) => return resp,
        };
        if name.is_empty() || !safe_tsv_field(name) {
            return failure_json("poi_delete", "invalid POI field", "invalid_poi");
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "poi-delete") else {
            return failure_json(
                "poi_delete",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("poi_delete", &format!("map not found: {id}"), "map_not_found");
        };
        let poi_path = rec.content_dir.join(POI_FILENAME);
        let lines = match read_poi_lines(&poi_path) {
            Ok(l) => l,
            Err(e) => return failure_json("poi_delete", &e, "poi_store_corrupt"),
        };
        let mut kept = Vec::with_capacity(lines.len());
        let mut removed = false;
        for line in lines {
            let fields = split_poi_line(&line);
            if fields[0] == name && !is_stair_fields(&fields) {
                removed = true;
            } else {
                kept.push(line);
            }
        }
        if !removed {
            return failure_json("poi_delete", &format!("POI not found: {name}"), "poi_not_found");
        }
        if let Err(e) = write_poi_lines(&poi_path, &kept) {
            return failure_json("poi_delete", &e, "poi_store_write_failed");
        }
        json!({
            "action": "poi_delete",
            "success": true,
            "map_id": id,
            "name": name,
        })
        .to_string()
    }

    pub fn list_stairs_json(&self, map_id: &str) -> String {
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("list_stairs", &e, "invalid_map_name"),
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("list_stairs", "map not found", "map_not_found");
        };
        let lines = match read_poi_lines(&rec.content_dir.join(POI_FILENAME)) {
            Ok(l) => l,
            Err(e) => return failure_json("list_stairs", &e, "stair_store_read_failed"),
        };
        match stairs_response_json("list_stairs", &rec, &lines) {
            Ok(resp) => resp,
            Err(e) => failure_json("list_stairs", &e, "stair_store_read_failed"),
        }
    }

    pub fn set_stair_json(&self, map_id: &str, stair_id: &str, annotation_json: &str) -> String {
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("set_stair", &e, "invalid_map_name"),
        };
        let storage_name = match stair_poi_name(stair_id) {
            Ok(n) => n,
            Err(e) => return failure_json("set_stair", &e, "invalid_stair"),
        };
        let parsed = match parse_json(annotation_json) {
            Ok(v) => v,
            Err(e) => return failure_json("set_stair", &e.message, "invalid_stair"),
        };
        let mut stair = match stair_from_json_val(stair_id, &parsed, false) {
            Ok(s) => s,
            Err(e) => return failure_json("set_stair", &e.message, "invalid_stair"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "stair-set") else {
            return failure_json("set_stair", "map write in progress", "map_write_in_progress");
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("set_stair", "map not found", "map_not_found");
        };
        if stair.content_epoch != rec.content_epoch {
            return failure_json(
                "set_stair",
                "map content changed; reload before saving",
                "content_epoch_conflict",
            );
        }
        let map_frame = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        if stair.frame_id != map_frame {
            return failure_json(
                "set_stair",
                "annotation frame does not match map",
                "frame_id_conflict",
            );
        }
        stair.content_epoch = rec.content_epoch;
        stair.frame_id = map_frame.to_owned();
        // Geometry is derived server-side from saved map.pcd, never client-supplied.
        stair.geometry = match load_pcd_file(&rec.content_dir.join("map.pcd")) {
            Ok(pts) => {
                let bounds = LtMapBounds {
                    enabled: 1,
                    _pad: [0; 7],
                    min_x: stair.minimum.x,
                    min_y: stair.minimum.y,
                    min_z: stair.minimum.z,
                    max_x: stair.maximum.x,
                    max_y: stair.maximum.y,
                    max_z: stair.maximum.z,
                };
                recognize_stair_geometry(
                    &pts,
                    &bounds,
                    LtMapPointXyz {
                        x: stair.lower.x as f32,
                        y: stair.lower.y as f32,
                        z: stair.lower.z as f32,
                    },
                    LtMapPointXyz {
                        x: stair.upper.x as f32,
                        y: stair.upper.y as f32,
                        z: stair.upper.z as f32,
                    },
                    &LtMapStairRecognitionOptions::default(),
                )
            }
            Err(_) => StairGeometry {
                reason: "source_cloud_unavailable".into(),
                ..StairGeometry::default()
            },
        };
        let poi_path = rec.content_dir.join(POI_FILENAME);
        let mut lines = match read_poi_lines(&poi_path) {
            Ok(l) => l,
            Err(e) => return failure_json("set_stair", &e, "stair_store_write_failed"),
        };
        for line in &lines {
            let fields = split_poi_line(line);
            if fields[0] == storage_name && !is_stair_fields(&fields) {
                return failure_json(
                    "set_stair",
                    "stair id conflicts with an existing POI",
                    "poi_name_conflict",
                );
            }
        }
        lines.retain(|line| split_poi_line(line)[0] != storage_name);
        let stair_json = serialize_stair_json(&stair);
        let tags = format!(
            "{{\"schema_version\":\"{STAIR_SCHEMA}\",\"type\":\"stairs\",\"stair\":{stair_json}}}"
        );
        lines.push(format!("{storage_name}\t{}\t0\t0\t0\t0\t0\t{tags}", stair.frame_id));
        let resp = match stairs_response_json("set_stair", &rec, &lines) {
            Ok(r) => r,
            Err(e) => return failure_json("set_stair", &e, "stair_store_write_failed"),
        };
        if let Err(e) = write_poi_lines(&poi_path, &lines) {
            return failure_json("set_stair", &e, "stair_store_write_failed");
        }
        resp
    }

    pub fn delete_stair_json(&self, map_id: &str, stair_id: &str, content_epoch: u64) -> String {
        let id = match MapStore::normalize_map_id(map_id) {
            Ok(id) => id,
            Err(e) => return failure_json("delete_stair", &e, "invalid_map_name"),
        };
        let storage_name = match stair_poi_name(stair_id) {
            Ok(n) => n,
            Err(e) => return failure_json("delete_stair", &e, "invalid_stair"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "stair-delete") else {
            return failure_json("delete_stair", "map write in progress", "map_write_in_progress");
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("delete_stair", "map not found", "map_not_found");
        };
        if content_epoch != rec.content_epoch as u64 {
            return failure_json(
                "delete_stair",
                "map content changed; reload before deleting",
                "content_epoch_conflict",
            );
        }
        let poi_path = rec.content_dir.join(POI_FILENAME);
        let mut lines = match read_poi_lines(&poi_path) {
            Ok(l) => l,
            Err(e) => return failure_json("delete_stair", &e, "stair_store_write_failed"),
        };
        let before = lines.len();
        lines.retain(|line| {
            let fields = split_poi_line(line);
            !(fields[0] == storage_name && is_stair_fields(&fields))
        });
        if lines.len() == before {
            return failure_json("delete_stair", "stair annotation not found", "stair_not_found");
        }
        let resp = match stairs_response_json("delete_stair", &rec, &lines) {
            Ok(r) => r,
            Err(e) => return failure_json("delete_stair", &e, "stair_store_write_failed"),
        };
        if let Err(e) = write_poi_lines(&poi_path, &lines) {
            return failure_json("delete_stair", &e, "stair_store_write_failed");
        }
        resp
    }
}

fn read_no_go_regions(
    path: &Path,
    expected_frame_id: &str,
) -> Result<Vec<NoGoRegion>, (&'static str, String)> {
    let text = match fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(("io_error", format!("failed to read {NO_GO_FILENAME}: {e}"))),
    };
    parse_no_go_regions_json_for_frame(&text, expected_frame_id)
        .map_err(|e| ("corrupt_no_go", e.message))
}

fn safe_tsv_field(value: &str) -> bool {
    !value.bytes().any(|b| matches!(b, b'\t' | b'\r' | b'\n'))
}

fn split_poi_line(line: &str) -> Vec<&str> {
    let trimmed = line.strip_suffix('\r').unwrap_or(line);
    trimmed.split('\t').collect()
}

fn valid_poi_fields(fields: &[&str]) -> bool {
    if fields.len() != 8
        || fields[0].is_empty()
        || fields[1].is_empty()
        || (fields[5] != "0" && fields[5] != "1")
    {
        return false;
    }
    for idx in [2, 3, 4, 6] {
        if !fields[idx].parse::<f64>().is_ok_and(f64::is_finite) {
            return false;
        }
    }
    matches!(serde_json::from_str::<Value>(fields[7]), Ok(Value::Object(_)))
}

fn is_stair_fields(fields: &[&str]) -> bool {
    serde_json::from_str::<Value>(fields[7])
        .ok()
        .and_then(|v| v.get("schema_version").and_then(Value::as_str).map(str::to_owned))
        .is_some_and(|s| s == STAIR_SCHEMA)
}

fn stair_poi_name(stair_id: &str) -> Result<String, String> {
    if stair_id.len() > 128 || !MapStore::is_valid_map_id(stair_id) {
        return Err("stair id must be a non-empty identifier of at most 128 characters".into());
    }
    Ok(format!("stair:{stair_id}"))
}

fn read_poi_lines(path: &Path) -> Result<Vec<String>, String> {
    if !path.exists() {
        return Ok(Vec::new());
    }
    let text = fs::read_to_string(path).map_err(|_| "failed to read POI store".to_owned())?;
    let mut lines = Vec::new();
    for raw in text.lines() {
        let line = raw.strip_suffix('\r').unwrap_or(raw);
        let fields = split_poi_line(line);
        if !valid_poi_fields(&fields) {
            return Err("POI store is corrupt".into());
        }
        lines.push(line.to_owned());
    }
    Ok(lines)
}

fn write_poi_lines(path: &Path, lines: &[String]) -> Result<(), String> {
    let mut buf = String::new();
    for line in lines {
        buf.push_str(line);
        buf.push('\n');
    }
    write_text_atomic(path, &buf)
}

fn stairs_response_json(
    action: &str,
    record: &MapRecord,
    lines: &[String],
) -> Result<String, String> {
    let mut stairs: Vec<StairAnnotation> = Vec::new();
    for line in lines {
        let fields = split_poi_line(line);
        if !is_stair_fields(&fields) {
            continue;
        }
        let tags = parse_json(fields[7]).map_err(|e| e.message)?;
        let tags_obj = tags.as_object("stair tags").map_err(|e| e.message)?;
        let ann = tags_obj
            .get("stair")
            .ok_or_else(|| "stair annotation missing".to_owned())?;
        let ann_obj = ann.as_object("stair annotation").map_err(|e| e.message)?;
        let id = ann_obj
            .get("id")
            .ok_or_else(|| "stair id missing".to_owned())?
            .as_str("stair id")
            .map_err(|e| e.message)?;
        let stair = stair_from_json_val(id, ann, true).map_err(|e| e.message)?;
        let expected_name = stair_poi_name(id)?;
        if fields[0] != expected_name || fields[1] != stair.frame_id {
            return Err("stair storage identity is inconsistent".into());
        }
        stairs.push(stair);
    }
    stairs.sort_by(|a, b| a.id.cmp(&b.id));
    let items: Vec<Value> = stairs
        .iter()
        .map(|s| serde_json::from_str::<Value>(&serialize_stair_json(s)).unwrap_or(Value::Null))
        .collect();
    Ok(json!({
        "action": action,
        "success": true,
        "map_id": record.map_id,
        "content_epoch": record.content_epoch,
        "stairs": items,
    })
    .to_string())
}

fn req_str<'a>(obj: &'a Map<String, Value>, key: &str) -> Result<&'a str, String> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("missing or invalid string field: {key}"))
}

fn req_str_or<'a>(obj: &'a Map<String, Value>, key: &str, default: &'a str) -> &'a str {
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

fn req_f64_or(obj: &Map<String, Value>, key: &str, default: f64) -> f64 {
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
            min_x: req_f64_or(obj, "min_x", -1e6),
            min_y: req_f64_or(obj, "min_y", -1e6),
            min_z: req_f64_or(obj, "min_z", -1e6),
            max_x: req_f64_or(obj, "max_x", 1e6),
            max_y: req_f64_or(obj, "max_y", 1e6),
            max_z: req_f64_or(obj, "max_z", 1e6),
        };
    }
    if let Some(b) = obj.get("bounds").and_then(Value::as_object) {
        let any_axis = ["min_x", "max_x", "min_y", "max_y", "min_z", "max_z"]
            .iter()
            .any(|k| b.get(*k).and_then(Value::as_f64).is_some_and(f64::is_finite));
        if !any_axis {
            return LtMapBounds::default();
        }
        return LtMapBounds {
            enabled: 1,
            _pad: [0; 7],
            min_x: req_f64_or(b, "min_x", -1e6),
            min_y: req_f64_or(b, "min_y", -1e6),
            min_z: req_f64_or(b, "min_z", -1e6),
            max_x: req_f64_or(b, "max_x", 1e6),
            max_y: req_f64_or(b, "max_y", 1e6),
            max_z: req_f64_or(b, "max_z", 1e6),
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

    fn dispatch_sync_or_async(
        &mut self,
        sync_fn: impl FnOnce(&mut SaveCoordinator) -> String,
        async_fn: impl FnOnce(&mut SaveCoordinator) -> (String, Option<crate::save_coord::SaveCommitWork>),
    ) -> String {
        match self {
            Self::Direct(c) => sync_fn(c),
            Self::Shared(mu) => {
                let mut c = mu.lock().unwrap_or_else(|e| e.into_inner());
                let (reply, work) = async_fn(&mut c);
                if let Some(w) = work {
                    c.enqueue_commit_work(w);
                }
                reply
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

    let need_str = |key: &str| -> Result<&str, (String, String)> {
        req_str(obj, key).map_err(|e| ("invalid_request".into(), e))
    };
    let need_f64 = |key: &str| -> Result<f64, (String, String)> {
        req_f64(obj, key).map_err(|e| ("invalid_request".into(), e))
    };
    let no_sc = || ("internal_error".into(), "SaveMap coordinator is unavailable".into());
    let record_reply = |act: &str, ok_msg: &str, fail_code: &str, res: Result<MapRecord, String>| match res {
        Ok(rec) => json!({
            "action": act,
            "success": true,
            "message": ok_msg,
            "record": record_value(&rec, false),
        })
        .to_string(),
        Err(e) => failure_json(act, &e, store_err_reason(&e, fail_code)),
    };

    let result: Result<String, (String, String)> = (|| match action {
        "ping" => Ok(ping_json()),
        "list_maps" => Ok(service.list_maps_json()),
        "get_map_types" => Ok(service.get_map_types_json()),
        "get_record" => Ok(service.get_record_json(need_str("map_id")?)),
        "get_active_map" => Ok(service.get_active_map_json()),
        "get_health" => Ok(service.get_health_json(req_str_or(obj, "map_id", ""))),
        "validate_artifacts" => {
            let map_id = need_str("map_id")?;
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
        "get_bundle" => Ok(service.get_bundle_json(req_str_or(obj, "map_id", ""), need_str("capability")?)),
        "get_map_points" => Ok(service.get_map_points_json(
            req_str_or(obj, "map_id", ""),
            req_u64_or(obj, "max_points", 0),
        )),
        "get_surface_map" => Ok(service.get_surface_map_json(
            need_str("map_id")?,
            req_f64_or(obj, "headroom_m", 0.6),
            req_f64_or(obj, "radius_m", 0.2),
            req_f64_or(obj, "max_hole_area_m2", 0.25),
            req_f64_or(obj, "max_slope", 0.6),
        )),
        "save_map" => {
            let sc = save_coord.as_mut().ok_or_else(no_sc)?;
            let (request_id, map_id) = (need_str("request_id")?, need_str("map_id")?);
            let scene_type = match obj.get("scene_type") {
                None | Some(Value::Null) => SceneType::Indoor,
                Some(Value::String(raw)) => SceneType::parse(raw).ok_or_else(|| {
                    (
                        "invalid_scene_type".into(),
                        "scene_type must be 'indoor' or 'outdoor'".into(),
                    )
                })?,
                Some(_) => {
                    return Err((
                        "invalid_scene_type".into(),
                        "scene_type must be 'indoor' or 'outdoor'".into(),
                    ))
                }
            };
            Ok(sc.with_mut(|c| {
                c.save_map_json_with_scene(
                    request_id,
                    map_id,
                    req_bool_or(obj, "auto_process", true),
                    scene_type,
                )
            }))
        }
        "process_save_map" => {
            let sc = save_coord.as_mut().ok_or_else(no_sc)?;
            let job_id = need_str("job_id")?;
            Ok(sc.dispatch_sync_or_async(
                |c| c.process_save_map_json(job_id),
                |c| c.start_process_save_map_async(job_id),
            ))
        }
        "reoptimize_save_map" => {
            let sc = save_coord.as_mut().ok_or_else(no_sc)?;
            let (job_id, request_id) = (need_str("job_id")?, need_str("request_id")?);
            Ok(sc.dispatch_sync_or_async(
                |c| c.reoptimize_save_map_json(job_id, request_id),
                |c| c.start_reoptimize_save_map_async(job_id, request_id),
            ))
        }
        "get_save_map_status" => {
            let sc = save_coord.as_ref().ok_or_else(no_sc)?;
            let job_id = need_str("job_id")?;
            Ok(sc.with_ref(|c| c.get_status_json(job_id)))
        }
        "list_save_map_jobs" | "list_operations" => match save_coord.as_ref() {
            Some(sc) => Ok(sc.with_ref(|c| c.list_jobs_json(action, req_u64_or(obj, "limit", 100) as usize))),
            None => Ok(json!({"action": action, "success": true, "jobs": [], "operations": []}).to_string()),
        },
        "cancel_save_map" => {
            let sc = save_coord.as_mut().ok_or_else(no_sc)?;
            let job_id = need_str("job_id")?;
            Ok(sc.with_mut(|c| c.cancel_save_map_json(job_id)))
        }
        "retry_save_map" => {
            let sc = save_coord.as_mut().ok_or_else(no_sc)?;
            let job_id = need_str("job_id")?;
            Ok(sc.dispatch_sync_or_async(
                |c| c.retry_save_map_json(job_id),
                |c| c.start_retry_save_map_async(job_id),
            ))
        }
        "activate_map" => {
            let handler = activation_handler
                .as_mut()
                .ok_or_else(|| ("internal_error".into(), "map activation handler is unavailable".into()))?;
            handler(
                need_str("operation")?,
                req_str_or(obj, "map_id", ""),
                req_str_or(obj, "caller", "mode-controller"),
                req_str_or(obj, "reason", "product switch map activation"),
            )
            .map_err(|e| ("invalid_request".into(), e))
        }
        "delete_map" => {
            let map_id = need_str("map_id")?;
            match service.store().delete_map(map_id) {
                Ok(()) => Ok(json!({"action": "delete_map", "success": true, "message": "deleted", "map_id": map_id}).to_string()),
                Err(e) => Ok(failure_json("delete_map", &e, store_err_reason(&e, "delete_failed"))),
            }
        }
        "rename_map" => Ok(record_reply(
            "rename_map",
            "renamed",
            "rename_failed",
            service.store().rename_map(need_str("map_id")?, need_str("new_map_id")?),
        )),
        "get_no_go_regions" => Ok(service.get_no_go_regions_json(need_str("map_id")?)),
        "set_no_go_region" => {
            let map_id = need_str("map_id")?;
            let polygon = match obj.get("polygon").or_else(|| obj.get("points")) {
                Some(Value::Array(items)) => {
                    let mut poly = Vec::with_capacity(items.len());
                    for item in items {
                        let pt = if let Some(arr) = item.as_array() {
                            if arr.len() < 2 {
                                return Err(("invalid_request".into(), "polygon vertex requires at least 2 coordinates".into()));
                            }
                            let (Some(x), Some(y)) = (arr[0].as_f64(), arr[1].as_f64()) else {
                                return Err(("invalid_request".into(), "polygon vertex coordinates must be numbers".into()));
                            };
                            [x, y]
                        } else if let Some(pobj) = item.as_object() {
                            let (Some(x), Some(y)) = (
                                pobj.get("x").and_then(Value::as_f64),
                                pobj.get("y").and_then(Value::as_f64),
                            ) else {
                                return Err(("invalid_request".into(), "polygon vertex requires finite x and y".into()));
                            };
                            [x, y]
                        } else {
                            return Err(("invalid_request".into(), "polygon vertex must be [x, y] or {x, y}".into()));
                        };
                        if !pt[0].is_finite() || !pt[1].is_finite() {
                            return Err(("invalid_request".into(), "polygon vertex coordinates must be finite".into()));
                        }
                        poly.push(pt);
                    }
                    poly
                }
                Some(Value::Null) | None => Vec::new(),
                Some(_) => return Err(("invalid_request".into(), "polygon must be an array of vertices".into())),
            };
            let region = NoGoRegion {
                id: need_str("region_id")?.to_owned(),
                min: [need_f64("min_x")?, need_f64("min_y")?, need_f64("min_z")?],
                max: [need_f64("max_x")?, need_f64("max_y")?, need_f64("max_z")?],
                label: req_str_or(obj, "region_label", "").to_owned(),
                kind: req_str_or(obj, "region_kind", "no_go").to_owned(),
                polygon,
            };
            Ok(service.set_no_go_region_json(map_id, region, req_u64_or(obj, "expected_content_epoch", 0)))
        }
        "delete_no_go_region" => Ok(service.delete_no_go_region_json(
            need_str("map_id")?,
            need_str("region_id")?,
            req_u64_or(obj, "expected_content_epoch", 0),
        )),
        "get_glass_barriers" => Ok(service.get_glass_barriers_json(need_str("map_id")?)),
        "set_glass_barrier" => {
            let map_id = need_str("map_id")?;
            let kind = match req_str_or(obj, "kind", "wall").trim().to_ascii_lowercase().as_str() {
                "wall" | "glass_wall" => GlassBarrierKind::Wall,
                "door" | "glass_door" => GlassBarrierKind::Door,
                _ => {
                    return Err((
                        "invalid_request".into(),
                        "glass barrier kind must be 'wall' or 'door'".into(),
                    ))
                }
            };
            let parse_pt2 = |key: &str| -> Result<[f64; 2], (String, String)> {
                let arr = obj
                    .get(key)
                    .and_then(Value::as_array)
                    .filter(|a| a.len() >= 2)
                    .ok_or_else(|| ("invalid_request".into(), format!("missing 2D point '{key}'")))?;
                let (Some(x), Some(y)) = (arr[0].as_f64(), arr[1].as_f64()) else {
                    return Err(("invalid_request".into(), format!("non-numeric point '{key}'")));
                };
                Ok([x, y])
            };
            let barrier = GlassBarrierRecord {
                id: need_str("barrier_id")?.to_owned(),
                kind,
                p0: parse_pt2("p0")?,
                p1: parse_pt2("p1")?,
                z_min: need_f64("z_min")?,
                z_max: need_f64("z_max")?,
                source: req_str_or(obj, "source", "manual").to_owned(),
            };
            Ok(service.set_glass_barrier_json(
                map_id,
                barrier,
                req_u64_or(obj, "expected_content_epoch", 0),
            ))
        }
        "delete_glass_barrier" => Ok(service.delete_glass_barrier_json(
            need_str("map_id")?,
            need_str("barrier_id")?,
            req_u64_or(obj, "expected_content_epoch", 0),
        )),
        "import_pcd" => {
            let cleanup_ops = if obj.get("operations").is_some_and(|v| !v.is_null()) {
                parse_edit_ops(obj).map_err(|e| ("invalid_operations".into(), e))?
            } else {
                Vec::new()
            };
            Ok(service.import_pcd_json(
                need_str("map_id")?,
                need_str("source_path")?,
                req_f64_or(obj, "voxel_size", 0.0),
                parse_bounds(obj),
                &cleanup_ops,
            ))
        }
        "crop_pcd" => Ok(service.crop_pcd_json(
            need_str("map_id")?,
            parse_bounds(obj),
            req_bool_or(obj, "invert", false),
            req_f64_or(obj, "voxel_size", 0.0),
        )),
        "preview_source_edits" | "save_edited_source" => {
            let map_id = need_str("map_id")?;
            let new_id = if action == "save_edited_source" {
                Some(need_str("new_map_id")?)
            } else {
                None
            };
            let ops = parse_edit_ops(obj).map_err(|e| ("invalid_operations".into(), e))?;
            Ok(service.source_edits_json(
                action,
                map_id,
                new_id,
                req_u64_or(obj, "expected_source_content_epoch", 0),
                &ops,
            ))
        }
        "build_occupancy_snapshot" => {
            Ok(service.build_grid_artifact_json(action, need_str("map_id")?))
        }
        "build_octomap_artifact" => Ok(service.build_octomap_artifact_json(need_str("map_id")?, obj)),
        "get_voxel_edits" => Ok(service.get_voxel_edits_json(need_str("map_id")?)),
        "edit_octomap_voxels" => Ok(service.edit_octomap_voxels_json(need_str("map_id")?, obj)),
        "list_poi" => Ok(service.list_poi_json(req_str_or(obj, "map_id", ""))),
        "set_poi" => Ok(service.set_poi_json(
            req_str_or(obj, "map_id", ""),
            need_str("name")?,
            need_f64("x_m")?,
            need_f64("y_m")?,
            need_f64("z_m")?,
            req_f64_or(obj, "yaw_rad", 0.0),
            req_bool_or(obj, "has_yaw", false),
            req_str_or(obj, "frame_id", "map"),
            req_str_or(obj, "tags_json", "{}"),
        )),
        "delete_poi" => Ok(service.delete_poi_json(req_str_or(obj, "map_id", ""), need_str("name")?)),
        "list_stairs" => Ok(service.list_stairs_json(need_str("map_id")?)),
        "set_stair" => Ok(service.set_stair_json(need_str("map_id")?, need_str("stair_id")?, need_str("annotation_json")?)),
        "delete_stair" => Ok(service.delete_stair_json(
            need_str("map_id")?,
            need_str("stair_id")?,
            req_u64_or(obj, "content_epoch", 0),
        )),
        "open_artifact" => Ok(service.open_artifact_json(
            req_str_or(obj, "map_id", ""),
            req_str_or(obj, "capability", ""),
            req_str_or(obj, "job_id", ""),
        )),
        other => Err(("unknown_action".into(), format!("unknown service action: {other}"))),
    })();

    match result {
        Ok(json) => json,
        Err((code, msg)) => failure_json(action, &msg, &code),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
    use lingtu_map_core_rs::spatial_chunks::{MANIFEST_MAGIC, MANIFEST_VERSION};

    use crate::save_coord::{
        commit_captured_map, prewarm_spatial_chunks_with_options, write_map_pcd_with_preview,
        PREVIEW_MAX_POINTS,
    };

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    fn temp_dir(tag: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "lingtu_maps_rt_svc_{tag}_{}_{seq}_{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).expect("mkdir temp_dir");
        dir
    }

    fn make_cloud(count: usize) -> Vec<LtMapPointXyz> {
        let mut pts = Vec::with_capacity(count);
        for i in 0..count {
            let jitter = ((i / 500) % 250) as f32 * 0.01;
            pts.push(LtMapPointXyz {
                x: -25.0 + (i % 25) as f32 * 3.0 + jitter,
                y: -22.0 + ((i / 25) % 20) as f32 * 3.0 + jitter,
                z: -0.5 + (i % 30) as f32 * 0.1,
            });
        }
        pts
    }

    fn verify_chunks_manifest(pcd_path: &Path, expected_points: u64, expected_chunk_size: f32) {
        let chunks_dir = pcd_path.parent().unwrap().join(".chunks");
        let manifest_path = chunks_dir.join("manifest.bin");
        assert!(manifest_path.is_file(), "manifest.bin missing");
        for entry in fs::read_dir(&chunks_dir).unwrap().flatten() {
            assert_ne!(
                entry.path().extension().and_then(|s| s.to_str()),
                Some("tmp"),
                "stray .tmp file in .chunks/"
            );
        }
        let bytes = fs::read(&manifest_path).unwrap();
        assert!(bytes.len() >= 72);
        assert_eq!(&bytes[0..8], &MANIFEST_MAGIC);
        let version = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
        let tile_count = u32::from_le_bytes(bytes[12..16].try_into().unwrap());
        let stored_size = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
        let stored_mtime = i64::from_le_bytes(bytes[24..32].try_into().unwrap());
        let total_points = u64::from_le_bytes(bytes[32..40].try_into().unwrap());
        let chunk_size = f32::from_le_bytes(bytes[40..44].try_into().unwrap());
        assert_eq!(version, MANIFEST_VERSION);
        assert!(tile_count > 1);
        assert_eq!(total_points, expected_points);
        assert!((chunk_size - expected_chunk_size).abs() < 1e-4);
        assert_eq!(bytes.len(), 72 + tile_count as usize * 16);

        let meta = fs::metadata(pcd_path).unwrap();
        assert_eq!(stored_size, meta.len());
        let disk_mtime = meta
            .modified()
            .unwrap()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
            .min(i64::MAX as u128) as i64;
        assert_eq!(stored_mtime, disk_mtime);

        let mut tile_sum = 0u64;
        for idx in 0..tile_count as usize {
            let off = 72 + idx * 16;
            let cx = i32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
            let cy = i32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap());
            let cnt = u32::from_le_bytes(bytes[off + 8..off + 12].try_into().unwrap());
            let tile_path = chunks_dir.join(format!("c_{cx}_{cy}.bin"));
            assert!(tile_path.is_file(), "missing tile {}", tile_path.display());
            assert_eq!(fs::metadata(&tile_path).unwrap().len(), cnt as u64 * 16);
            tile_sum += cnt as u64;
        }
        assert_eq!(tile_sum, expected_points);
    }

    #[test]
    fn preview_and_chunks_helper_roundtrip() {
        let dir = temp_dir("preview_chunks");
        let small = make_cloud(500);
        write_map_pcd_with_preview(&dir, &small).unwrap();
        assert!(dir.join("map.pcd").is_file());
        assert!(!dir.join("preview.pcd").exists());
        assert!(!prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 20.0, 120_000)
            .unwrap());
        assert!(!dir.join(".chunks").exists());
        assert!(
            prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 10.0, 100).unwrap()
        );
        verify_chunks_manifest(&dir.join("map.pcd"), 500, 10.0);

        // Below-threshold rewrite removes stale .chunks/.
        assert!(!prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 20.0, 120_000)
            .unwrap());
        assert!(!dir.join(".chunks").exists());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn import_crop_edit_and_save_parity_large_cloud() {
        let tmp = temp_dir("large_parity");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let count = 160_000usize;
        let pts = make_cloud(count);
        let src_pcd = tmp.join("source_large.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        // 1. import_pcd via dispatch on >150k points generates preview.pcd and .chunks/.
        let imp_req = json!({
            "action": "import_pcd",
            "map_id": "imported_large",
            "source_path": src_pcd.to_string_lossy(),
            "voxel_size": 0.0,
            "has_bounds": false,
        });
        let imp_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &imp_req.to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp_resp["action"], "import_pcd");
        assert_eq!(imp_resp["success"], true, "imp_resp={imp_resp}");
        assert_eq!(imp_resp["status"], "ready");
        assert_eq!(imp_resp["point_count"], count);
        assert_eq!(imp_resp["activation_ready"], true);
        assert!(imp_resp["content_epoch"].as_i64().unwrap() > 0);
        assert!(imp_resp["build_id"].as_str().unwrap().starts_with("SOURCE_MAP_IMPORT_"));

        let map_dir = store.map_path("imported_large").unwrap();
        assert!(map_dir.join("map.pcd").is_file());
        assert!(map_dir.join("preview.pcd").is_file());
        assert_eq!(
            read_pcd_declared_point_count(&map_dir.join("preview.pcd")).unwrap(),
            PREVIEW_MAX_POINTS as u64
        );
        verify_chunks_manifest(&map_dir.join("map.pcd"), count as u64, 20.0);

        // get_map_points uses preview.pcd and reports full source count.
        let pts_resp: Value =
            serde_json::from_str(&svc.get_map_points_json("imported_large", 1000)).unwrap();
        assert_eq!(pts_resp["success"], true);
        assert_eq!(pts_resp["point_count"], count);
        assert_eq!(pts_resp["returned"], 1000);

        // 2. save_edited_source preserves preview.pcd + .chunks/ above threshold and drops below.
        let edit_large: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "save_edited_source",
                "map_id": "imported_large",
                "new_map_id": "edited_large",
                "operations": []
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(edit_large["success"], true, "edit_large={edit_large}");
        let edited_large_dir = store.map_path("edited_large").unwrap();
        assert!(edited_large_dir.join("preview.pcd").is_file());
        verify_chunks_manifest(&edited_large_dir.join("map.pcd"), count as u64, 20.0);

        // 3. crop_pcd below threshold removes stale preview.pcd and .chunks/.
        let crop_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "crop_pcd",
                "map_id": "imported_large",
                "has_bounds": true,
                "min_x": -26.0, "min_y": -23.0, "min_z": -1.0,
                "max_x": -10.0, "max_y": -10.0, "max_z": 3.0,
                "invert": false,
                "voxel_size": 0.0
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(crop_resp["success"], true, "crop_resp={crop_resp}");
        assert!(crop_resp["after_points"].as_u64().unwrap() < 120_000);
        assert!(!map_dir.join("preview.pcd").exists());
        assert!(!map_dir.join(".chunks").exists());

        // 4. commit_captured_map on >150k points generates preview.pcd and .chunks/.
        let cap_dir = tmp.join("capture");
        fs::create_dir_all(&cap_dir).unwrap();
        let cap_pcd = cap_dir.join("map.pcd");
        fs::copy(&src_pcd, &cap_pcd).unwrap();
        let (_ep, committed_pts) =
            commit_captured_map(&store, "captured_large", &cap_dir, &cap_pcd, "map").unwrap();
        assert_eq!(committed_pts, count as u64);
        let cap_target = store.map_path("captured_large").unwrap();
        assert!(cap_target.join("preview.pcd").is_file());
        verify_chunks_manifest(&cap_target.join("map.pcd"), count as u64, 20.0);

        // 5. import_pcd with voxel_size, bounds, and error cases.
        let filtered_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "imported_filtered",
                "source_path": src_pcd.to_string_lossy(),
                "voxel_size": 2.0,
                "has_bounds": true,
                "min_x": -26.0, "min_y": -23.0, "min_z": -1.0,
                "max_x": 0.0, "max_y": 0.0, "max_z": 3.0,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(filtered_resp["success"], true);
        let filtered_cnt = filtered_resp["point_count"].as_u64().unwrap();
        assert!(filtered_cnt > 0 && filtered_cnt < 5000);

        let empty_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "imported_empty",
                "source_path": src_pcd.to_string_lossy(),
                "has_bounds": true,
                "min_x": 900.0, "min_y": 900.0, "min_z": 900.0,
                "max_x": 901.0, "max_y": 901.0, "max_z": 901.0,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(empty_resp["success"], false);
        assert_eq!(empty_resp["reason_code"], "empty_after_filter");

        let missing_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "imported_missing",
                "source_path": tmp.join("does_not_exist.pcd").to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(missing_resp["success"], false);
        assert_eq!(missing_resp["reason_code"], "source_pcd_not_found");

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn import_pcd_supports_optional_outlier_cleanup() {
        let tmp = temp_dir("import_cleanup");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store);

        // Tight cluster of 40 points near origin plus 1 far outlier at (50, 50, 50).
        let mut pts = Vec::new();
        for ix in 0..8 {
            for iy in 0..5 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.05,
                    y: iy as f32 * 0.05,
                    z: 0.0,
                });
            }
        }
        pts.push(LtMapPointXyz {
            x: 50.0,
            y: 50.0,
            z: 50.0,
        });
        let src_pcd = tmp.join("noisy.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        let resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "cleaned_import",
                "source_path": src_pcd.to_string_lossy(),
                "voxel_size": 0.0,
                "operations": [
                    {"operation": "statistical", "neighbors": 10, "std_ratio": 1.5}
                ]
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(resp["success"], true, "resp={resp}");
        assert_eq!(resp["point_count"], 40);
        assert_eq!(resp["activation_ready"], true);

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn rpc_parity_bundle_artifact_nogo_stairs_octomap_and_edits() {
        let tmp = temp_dir("rpc_parity");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let pts = make_cloud(400);
        let src_pcd = tmp.join("seed.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        // Import yields PCD-native activation-ready map with READY state.
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "site_a",
                "source_path": src_pcd.to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true, "imp={imp}");
        assert_eq!(imp["activation_ready"], true);
        let rec: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "get_record", "map_id": "site_a"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(rec["record"]["state"], "READY");

        // get_bundle & open_artifact emit full identity metadata.
        let bundle: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "get_bundle", "map_id": "site_a", "capability": "source_pointcloud"})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(bundle["success"], true, "bundle={bundle}");
        assert_eq!(bundle["schema_version"], "map.bundle");
        assert_eq!(bundle["artifact"]["type"], "POINTCLOUD");

        let miss_bundle: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "get_bundle", "map_id": "site_a", "capability": "navigation_safety_3d"})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(miss_bundle["success"], false);
        assert_eq!(miss_bundle["reason_code"], "missing_capability");

        let art: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "open_artifact", "map_id": "site_a", "capability": "source_pointcloud"})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(art["success"], true, "art={art}");
        assert_eq!(art["schema_version"], "mapd.artifact.v1");
        assert_eq!(art["map_id"], "site_a");
        assert_eq!(art["frame_id"], "map");
        assert!(art["content_epoch"].as_i64().unwrap() > 0);
        assert_eq!(art["artifact"]["type"], "POINTCLOUD");

        let miss_src: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "open_artifact", "job_id": "missing_job"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(miss_src["success"], false);
        assert_eq!(miss_src["reason_code"], "saved_source_missing");

        // build_octomap_artifact runs PCD-native metadata refresh and reports built.
        let octo: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "build_octomap_artifact",
                "map_id": "site_a",
                "octomap_resolution": 0.15,
                "octomap_frame_id": "map",
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(octo["success"], true, "octo={octo}");
        assert_eq!(octo["mode"], "pcd_native");
        assert_eq!(octo["activation_ready"], true);
        assert_eq!(octo["octomap_result"]["report"]["resolution"], 0.15);
        let epoch1 = octo["content_epoch"].as_u64().unwrap();

        // no_go writes canonical no_go.json and enforces expected_content_epoch.
        let nogo_bad: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_no_go_region",
                "map_id": "site_a",
                "expected_content_epoch": epoch1 + 999,
                "region_id": "z1",
                "min_x": 0.0, "min_y": 0.0, "min_z": -1.0,
                "max_x": 2.0, "max_y": 2.0, "max_z": 2.0,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(nogo_bad["success"], false);
        assert_eq!(nogo_bad["reason_code"], "source_epoch_mismatch");

        let nogo_ok: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_no_go_region",
                "map_id": "site_a",
                "expected_content_epoch": epoch1,
                "region_id": "z1",
                "region_label": "Drop",
                "min_x": 0.0, "min_y": 0.0, "min_z": -1.0,
                "max_x": 2.0, "max_y": 2.0, "max_z": 2.0,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(nogo_ok["success"], true, "nogo_ok={nogo_ok}");
        assert!(store.map_path("site_a").unwrap().join("no_go.json").is_file());
        let epoch2 = nogo_ok["content_epoch"].as_u64().unwrap();
        assert!(epoch2 > epoch1);

        let nogo_poly: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_no_go_region",
                "map_id": "site_a",
                "expected_content_epoch": epoch2,
                "region_id": "z_poly",
                "region_label": "L-Shape",
                "min_x": 0.0, "min_y": 0.0, "min_z": 2.5,
                "max_x": 4.0, "max_y": 4.0, "max_z": 5.0,
                "polygon": [[0.0, 0.0], [4.0, 0.0], [4.0, 1.0], [1.0, 1.0], [1.0, 4.0], [0.0, 4.0]],
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(nogo_poly["success"], true, "nogo_poly={nogo_poly}");
        let epoch3 = nogo_poly["content_epoch"].as_u64().unwrap();
        assert!(epoch3 > epoch2);
        let raw_nogo = fs::read_to_string(store.map_path("site_a").unwrap().join("no_go.json")).unwrap();
        let parsed_nogo: Value = serde_json::from_str(&raw_nogo).unwrap();
        let z_poly = parsed_nogo["regions"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == "z_poly")
            .expect("z_poly region persisted");
        assert_eq!(z_poly["polygon"].as_array().unwrap().len(), 6);
        assert_eq!(z_poly["min"][2], 2.5);
        assert_eq!(z_poly["max"][2], 5.0);

        // POI + stairs coexist in pois.tsv with conflict and epoch checks.
        let poi_set: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_poi",
                "map_id": "site_a",
                "name": "dock",
                "x_m": 1.0, "y_m": 2.0, "z_m": 0.0,
                "has_yaw": true, "yaw_rad": 0.5,
                "frame_id": "map",
                "tags_json": "{\"kind\":\"charger\"}"
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(poi_set["success"], true, "poi_set={poi_set}");
        assert!(store.map_path("site_a").unwrap().join("pois.tsv").is_file());

        let stair_ann = json!({
            "name": "North Stairs",
            "content_epoch": epoch3,
            "frame_id": "map",
            "bounds": {"min": {"x": 0.0, "y": 0.0, "z": -0.5}, "max": {"x": 3.0, "y": 2.0, "z": 2.5}},
            "lower": {"x": 0.2, "y": 1.0, "z": 0.0},
            "upper": {"x": 2.8, "y": 1.0, "z": 2.0}
        });
        let stair_set: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_stair",
                "map_id": "site_a",
                "stair_id": "north_1",
                "annotation_json": stair_ann.to_string(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(stair_set["success"], true, "stair_set={stair_set}");
        assert_eq!(stair_set["stairs"].as_array().unwrap().len(), 1);
        assert_eq!(stair_set["stairs"][0]["id"], "north_1");

        // list_poi excludes stair rows; list_stairs returns stair rows.
        let poi_list: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "list_poi", "map_id": "site_a"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(poi_list["pois"].as_object().unwrap().len(), 1);
        assert!(poi_list["pois"].get("dock").is_some());

        let stair_del: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "delete_stair",
                "map_id": "site_a",
                "stair_id": "north_1",
                "content_epoch": epoch3,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(stair_del["success"], true, "stair_del={stair_del}");
        assert!(stair_del["stairs"].as_array().unwrap().is_empty());

        // preview_source_edits returns Gateway preview fields; voxel edits report PCD-native status.
        let prev: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "preview_source_edits",
                "map_id": "site_a",
                "expected_source_content_epoch": epoch3,
                "operations": [{"operation": "voxel", "voxel_size": 2.0}],
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(prev["success"], true, "prev={prev}");
        assert_eq!(prev["source_content_epoch"], epoch3);
        assert!(prev["preview_points"].is_array());
        assert!(prev["preview_removed"].is_array());
        assert!(prev["preview_sample"].is_object());

        let vox_list: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "get_voxel_edits", "map_id": "site_a"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(vox_list["success"], true);
        assert_eq!(vox_list["count"], 0);

        let vox_edit: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "edit_octomap_voxels",
                "map_id": "site_a",
                "state": "occupied",
                "shape": "sphere",
                "x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "radius_m": 0.5
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(vox_edit["success"], false);
        assert_eq!(vox_edit["reason_code"], "octomap_missing");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies import_pcd and save_edited_source stage atomically, preserve annotations, and leave no partial dirs.
    #[test]
    fn import_and_edit_atomic_staging() {
        let tmp = temp_dir("import_edit_atomic");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let pts = make_cloud(200);
        let src_pcd = tmp.join("source.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

        let first: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "staged_a",
                "source_path": src_pcd.to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(first["success"], true, "first={first}");

        // Attach annotations to staged_a, then overwrite via import_pcd.
        let map_dir = store.map_path("staged_a").unwrap();
        fs::write(map_dir.join("no_go.json"), r#"{"regions":[]}"#).unwrap();
        fs::write(map_dir.join("pois.tsv"), "home\tmap\t0\t0\t0\t0\t0\t{}\n").unwrap();

        let second: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "staged_a",
                "source_path": src_pcd.to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(second["success"], true, "second={second}");
        assert!(second["content_epoch"].as_i64().unwrap() > first["content_epoch"].as_i64().unwrap());
        assert_eq!(fs::read_to_string(map_dir.join("no_go.json")).unwrap(), r#"{"regions":[]}"#);
        assert_eq!(
            fs::read_to_string(map_dir.join("pois.tsv")).unwrap(),
            "home\tmap\t0\t0\t0\t0\t0\t{}\n"
        );

        // Failed save_edited_source (empty after edit) leaves no partial target directory.
        let empty_edit: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "save_edited_source",
                "map_id": "staged_a",
                "new_map_id": "staged_empty",
                "operations": [{
                    "operation": "keep_inside",
                    "bounds": {
                        "min_x": 900.0, "min_y": 900.0, "min_z": 900.0,
                        "max_x": 901.0, "max_y": 901.0, "max_z": 901.0
                    }
                }]
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(empty_edit["success"], false);
        assert!(!store.map_path("staged_empty").unwrap().exists());

        // Zero stray staging/backup directories in map root.
        let stray: Vec<String> = fs::read_dir(store.root_dir())
            .unwrap()
            .flatten()
            .filter_map(|e| e.file_name().into_string().ok())
            .filter(|n| n.starts_with(".save_staging_") || n.starts_with(".save_backup_"))
            .collect();
        assert!(stray.is_empty(), "stray temp dirs: {stray:?}");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verify dispatch_query_json_shared never locks SaveCoordinator on non-save RPCs
    // and enqueues process/reoptimize/retry commits asynchronously without holding the Mutex.
    #[test]
    fn shared_query_lock_decoupled() {
        use lingtu_zenoh_bus::generated::messages as msg;

        use crate::save_coord::{
            run_commit_work_with_progress, SaveCoordinatorConfig,
        };

        let tmp = temp_dir("lock_decoupled");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());
        let sc = Mutex::new(SaveCoordinator::new(
            store.clone(),
            SaveCoordinatorConfig::default(),
        ));

        let src_pcd = tmp.join("src.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &make_cloud(600)).unwrap();

        // 1. Holding SaveCoordinator lock must not block non-save RPCs like list_maps / import_pcd.
        {
            let _held = sc.lock().unwrap();
            let listed: Value = serde_json::from_str(&dispatch_query_json_shared(
                &svc,
                Some(&sc),
                r#"{"action":"list_maps"}"#,
                None,
            ))
            .unwrap();
            assert_eq!(listed["success"], true);

            let imp: Value = serde_json::from_str(&dispatch_query_json_shared(
                &svc,
                Some(&sc),
                &json!({
                    "action": "import_pcd",
                    "map_id": "unlocked_import",
                    "source_path": src_pcd.to_string_lossy(),
                })
                .to_string(),
                None,
            ))
            .unwrap();
            assert_eq!(imp["success"], true, "import_pcd failed: {imp}");
        }

        // 2. Capture a SaveMap job with auto_process=false so process/reoptimize/retry can run.
        let saved: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({
                "action": "save_map",
                "request_id": "req-lock-1",
                "map_id": "async_site",
                "auto_process": false,
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(saved["accepted"], true);
        let job_id = saved["status"]["job_id"].as_str().unwrap().to_owned();

        let req = sc.lock().unwrap().drain_outbound_requests().pop().unwrap();
        let cap_pcd = PathBuf::from(&req.output_path);
        let cap_dir = cap_pcd.parent().unwrap().to_path_buf();
        fs::create_dir_all(cap_dir.join("patches")).unwrap();
        write_binary_xyz_pcd_file(&cap_pcd, &make_cloud(400)).unwrap();
        write_binary_xyz_pcd_file(&cap_dir.join("patches").join("0.pcd"), &make_cloud(400)).unwrap();
        fs::write(cap_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
        fs::write(cap_dir.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

        let ack = msg::SlamMapSnapshotAck {
            request_id: req.request_id,
            map_id: req.map_id,
            success: true,
            output_path: req.output_path,
            product_session_id: req.product_session_id,
            point_count: 400,
            ..Default::default()
        };
        assert!(sc.lock().unwrap().handle_snapshot_ack_async(&ack).is_none());

        // 3. process_save_map returns RUNNING immediately and enqueues commit work off-lock.
        let proc_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({"action": "process_save_map", "job_id": job_id}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(proc_resp["accepted"], true);
        assert_eq!(proc_resp["status"]["state"], "RUNNING");
        let work = sc.lock().unwrap().drain_pending_commits().pop().expect("process work");
        let res = run_commit_work_with_progress(&work, |_, _, _| {});
        sc.lock().unwrap().finish_commit_job(&work.job_id, res).unwrap();

        // 4. reoptimize_save_map returns RUNNING immediately without cloning/committing under lock.
        let reopt_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({
                "action": "reoptimize_save_map",
                "job_id": job_id,
                "request_id": "reopt_lock_1",
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(reopt_resp["accepted"], true, "reopt={reopt_resp}");
        assert_eq!(reopt_resp["status"]["state"], "RUNNING");
        let reopt_work = sc.lock().unwrap().drain_pending_commits().pop().expect("reopt work");
        assert!(reopt_work.clone_from_dir.is_some());
        assert!(!reopt_work.capture_dir.exists(), "capture dir must clone off-lock");
        let res = run_commit_work_with_progress(&reopt_work, |_, _, _| {});
        assert!(reopt_work.capture_dir.is_dir(), "capture dir should be cloned by worker");
        assert!(res.is_err(), "single-keyframe force_reoptimize should fail cleanly");
        assert!(sc.lock().unwrap().finish_commit_job(&reopt_work.job_id, res).is_err());
        let st_reopt: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({"action": "get_save_map_status", "job_id": "reopt_lock_1"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(st_reopt["status"]["state"], "FAILED");
        assert_eq!(st_reopt["status"]["reason_code"], "save_commit_failed");

        // 5. retry_save_map with cached PCD returns RUNNING and enqueues commit work off-lock.
        let retry_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({"action": "retry_save_map", "job_id": job_id}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(retry_resp["accepted"], true, "retry={retry_resp}");
        assert_eq!(retry_resp["status"]["state"], "RUNNING");
        let retry_work = sc.lock().unwrap().drain_pending_commits().pop().expect("retry work");
        let res = run_commit_work_with_progress(&retry_work, |_, _, _| {});
        sc.lock().unwrap().finish_commit_job(&retry_work.job_id, res).unwrap();

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn crop_cleans_semantic_and_keeps_xy_bounds_z() {
        let tmp = temp_dir("crop_semantic_bounds");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let pts = vec![
            LtMapPointXyz { x: 1.0, y: 1.0, z: 1.5 },
            LtMapPointXyz { x: 1.5, y: 1.5, z: -0.4 },
            LtMapPointXyz { x: 9.0, y: 9.0, z: 0.0 },
        ];
        let src_pcd = tmp.join("src.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "import_pcd", "map_id": "site_b", "source_path": src_pcd.to_string_lossy()})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true);
        let map_dir = store.map_path("site_b").unwrap();
        fs::write(map_dir.join("semantic_map.bin"), b"stale_semantic").unwrap();
        fs::write(map_dir.join("bbs3d.cache.bin"), b"stale_bbs3d").unwrap();

        // Partial XY-only bounds must keep z=1.5 and z=-0.4 points and delete stale derived files.
        let crop: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "crop_pcd",
                "map_id": "site_b",
                "bounds": {"min_x": 0.0, "max_x": 2.0, "min_y": 0.0, "max_y": 2.0}
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(crop["success"], true, "crop={crop}");
        assert_eq!(crop["after_points"], 2);
        assert!(!map_dir.join("semantic_map.bin").exists());
        assert!(!map_dir.join("bbs3d.cache.bin").exists());
        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies corrupt/mismatched no_go.json fails without overwriting, epoch allocation runs
    // before mutating no_go.json, and non-"map" frame_id maps (e.g. "odom") round-trip cleanly.
    #[test]
    fn nogo_preserves_corrupt_and_odom_frame() {
        let tmp = temp_dir("nogo_corrupt_odom");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let dir = store.map_path("odom_site").unwrap();
        fs::create_dir_all(&dir).unwrap();
        write_binary_xyz_pcd_file(&dir.join("map.pcd"), &make_cloud(20)).unwrap();
        fs::write(dir.join(".content_epoch"), "10\n").unwrap();
        fs::write(
            dir.join("metadata.json"),
            r#"{"frame_id":"odom","data_source":"test","source_profile":"test"}"#,
        )
        .unwrap();

        let make_region = |id: &str| NoGoRegion {
            id: id.into(),
            min: [0.0, 0.0, -0.5],
            max: [1.0, 1.0, 1.5],
            label: "Zone".into(),
            kind: "no_go".into(),
            polygon: Vec::new(),
        };

        // 1. Odom map writes and reads frame_id="odom" cleanly.
        let r1: Value = serde_json::from_str(&svc.set_no_go_region_json(
            "odom_site",
            make_region("z1"),
            0,
        ))
        .unwrap();
        assert_eq!(r1["success"], true, "r1={r1}");
        assert_eq!(r1["frame_id"], "odom");
        let on_disk_1 = fs::read_to_string(dir.join("no_go.json")).unwrap();
        assert!(on_disk_1.contains("\"frame_id\":\"odom\""));
        let g1: Value = serde_json::from_str(&svc.get_no_go_regions_json("odom_site")).unwrap();
        assert_eq!(g1["success"], true);
        assert_eq!(g1["regions"].as_array().unwrap().len(), 1);

        // 2. Epoch lock contention fails BEFORE mutating no_go.json.
        {
            let _ep_lock =
                MapLock::try_acquire(store.root_dir(), "__content_epoch__", "test").unwrap();
            let fail_set: Value = serde_json::from_str(&svc.set_no_go_region_json(
                "odom_site",
                make_region("z2"),
                0,
            ))
            .unwrap();
            assert_eq!(fail_set["success"], false);
            assert_eq!(fail_set["reason_code"], "io_error");
            assert_eq!(
                fs::read_to_string(dir.join("no_go.json")).unwrap(),
                on_disk_1,
                "no_go.json must remain untouched when epoch allocation fails"
            );

            let fail_del: Value =
                serde_json::from_str(&svc.delete_no_go_region_json("odom_site", "z1", 0)).unwrap();
            assert_eq!(fail_del["success"], false);
            assert_eq!(fail_del["reason_code"], "io_error");
            assert_eq!(fs::read_to_string(dir.join("no_go.json")).unwrap(), on_disk_1);
        }

        // 3. Corrupt JSON or mismatched frame fails without wiping no_go.json.
        let corrupt_payload = "{not valid json";
        fs::write(dir.join("no_go.json"), corrupt_payload).unwrap();
        for raw in [
            svc.get_no_go_regions_json("odom_site"),
            svc.set_no_go_region_json("odom_site", make_region("z2"), 0),
            svc.delete_no_go_region_json("odom_site", "z1", 0),
        ] {
            let resp: Value = serde_json::from_str(&raw).unwrap();
            assert_eq!(resp["success"], false, "expected failure: {resp}");
            assert_eq!(resp["reason_code"], "corrupt_no_go");
            assert_eq!(
                fs::read_to_string(dir.join("no_go.json")).unwrap(),
                corrupt_payload,
                "corrupt no_go.json must not be overwritten"
            );
        }

        let wrong_frame =
            r#"{"schema":"lingtu.no_go.v1","frame_id":"map","regions":[{"id":"keep","label":"","kind":"no_go","min":[0,0,0],"max":[1,1,1]}]}"#;
        fs::write(dir.join("no_go.json"), wrong_frame).unwrap();
        let mismatch: Value = serde_json::from_str(&svc.set_no_go_region_json(
            "odom_site",
            make_region("z3"),
            0,
        ))
        .unwrap();
        assert_eq!(mismatch["success"], false);
        assert_eq!(mismatch["reason_code"], "corrupt_no_go");
        assert_eq!(fs::read_to_string(dir.join("no_go.json")).unwrap(), wrong_frame);

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies build_grid, build_octomap, and crop_pcd never rewind .content_epoch to 1,
    // check strict active state after acquiring MapLock, and crop_pcd writes atomically.
    #[test]
    fn grid_and_crop_strict_epoch_and_active() {
        let tmp = temp_dir("strict_epoch_active");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let src_pcd = tmp.join("src.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &make_cloud(400)).unwrap();
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "import_pcd", "map_id": "site_x", "source_path": src_pcd.to_string_lossy()})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true);
        let dir = store.map_path("site_x").unwrap();
        let orig_epoch = fs::read_to_string(dir.join(".content_epoch")).unwrap();
        let orig_pcd = fs::read(dir.join("map.pcd")).unwrap();
        fs::write(dir.join("esdf.npz"), b"keep_until_swap").unwrap();

        // 1. Busy epoch allocator must fail build_grid and crop_pcd cleanly without rewinding
        //    .content_epoch to 1 or mutating map.pcd/derived artifacts.
        {
            let _ep_lock =
                MapLock::try_acquire(store.root_dir(), "__content_epoch__", "test").unwrap();
            let grid_fail: Value = serde_json::from_str(&svc.build_grid_artifact_json(
                "build_occupancy_snapshot",
                "site_x",
            ))
            .unwrap();
            assert_eq!(grid_fail["success"], false);
            assert_eq!(grid_fail["reason_code"], "io_error");
            assert_eq!(fs::read_to_string(dir.join(".content_epoch")).unwrap(), orig_epoch);

            let crop_fail: Value = serde_json::from_str(&svc.crop_pcd_json(
                "site_x",
                LtMapBounds::default(),
                false,
                0.0,
            ))
            .unwrap();
            assert_eq!(crop_fail["success"], false);
            assert_eq!(crop_fail["reason_code"], "io_error");
            assert_eq!(fs::read(dir.join("map.pcd")).unwrap(), orig_pcd);
            assert!(dir.join("esdf.npz").is_file(), "stale derived files must not be removed on early fail");
            assert_eq!(fs::read_to_string(dir.join(".content_epoch")).unwrap(), orig_epoch);
        }

        // 2. Corrupt active_map.txt is rejected strictly (not silently treated as empty).
        fs::write(store.active_state_path(), "bad/../../id\n").unwrap();
        let empty_obj = Map::new();
        for raw in [
            svc.build_grid_artifact_json("build_occupancy_snapshot", "site_x"),
            svc.build_octomap_artifact_json("site_x", &empty_obj),
            svc.crop_pcd_json("site_x", LtMapBounds::default(), false, 0.0),
        ] {
            let resp: Value = serde_json::from_str(&raw).unwrap();
            assert_eq!(resp["success"], false, "corrupt active_map.txt must fail: {resp}");
            assert_eq!(resp["reason_code"], "active_map_state_invalid");
        }
        let _ = fs::remove_file(store.active_state_path());

        // 3. Holding MapLock reports build_in_progress before checking active state.
        store.set_active_map_unlocked("site_x", false, None).unwrap();
        {
            let _lock = MapLock::try_acquire(store.root_dir(), "site_x", "test").unwrap();
            let resp: Value = serde_json::from_str(&svc.crop_pcd_json(
                "site_x",
                LtMapBounds::default(),
                false,
                0.0,
            ))
            .unwrap();
            assert_eq!(resp["reason_code"], "build_in_progress");
        }
        let active_conflict: Value = serde_json::from_str(&svc.crop_pcd_json(
            "site_x",
            LtMapBounds::default(),
            false,
            0.0,
        ))
        .unwrap();
        assert_eq!(active_conflict["reason_code"], "active_map_conflict");
        store.clear_active_map(Some("site_x")).unwrap();

        // 4. Successful crop_pcd swaps atomically with zero stray temp files.
        let crop_ok: Value = serde_json::from_str(&svc.crop_pcd_json(
            "site_x",
            LtMapBounds {
                enabled: 1,
                _pad: [0; 7],
                min_x: -26.0,
                min_y: -23.0,
                min_z: -1.0,
                max_x: 0.0,
                max_y: 0.0,
                max_z: 3.0,
            },
            false,
            0.0,
        ))
        .unwrap();
        assert_eq!(crop_ok["success"], true, "crop_ok={crop_ok}");
        assert!(!dir.join("esdf.npz").exists());
        let stray_tmps: Vec<String> = fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .filter_map(|e| e.file_name().into_string().ok())
            .filter(|n| n.contains(".tmp"))
            .collect();
        assert!(stray_tmps.is_empty(), "stray temp files: {stray_tmps:?}");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies read-only RPCs never block on MapLock (nor kick each other), while write RPCs
    // preserve mutual exclusion under MapLock.
    #[test]
    fn readonly_rpcs_succeed_under_write_lock() {
        let tmp = temp_dir("readonly_under_lock");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let src_pcd = tmp.join("src.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &make_cloud(200)).unwrap();
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "import_pcd", "map_id": "site_ro", "source_path": src_pcd.to_string_lossy()})
                .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true);

        let _write_lock = MapLock::try_acquire(store.root_dir(), "site_ro", "writer").unwrap();

        for raw in [
            svc.list_maps_json(),
            svc.get_map_points_json("site_ro", 100),
            svc.get_no_go_regions_json("site_ro"),
            svc.list_poi_json("site_ro"),
            svc.list_stairs_json("site_ro"),
            svc.get_record_json("site_ro"),
            svc.get_bundle_json("site_ro", "source_pointcloud"),
        ] {
            let resp: Value = serde_json::from_str(&raw).unwrap();
            assert_eq!(resp["success"], true, "read-only RPC failed under write lock: {resp}");
        }

        // Write RPCs still enforce MapLock exclusion.
        let set_nogo: Value = serde_json::from_str(&svc.set_no_go_region_json(
            "site_ro",
            NoGoRegion {
                id: "blocked".into(),
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
                label: "".into(),
                kind: "no_go".into(),
                polygon: Vec::new(),
            },
            0,
        ))
        .unwrap();
        assert_eq!(set_nogo["success"], false);
        assert_eq!(set_nogo["reason_code"], "map_write_in_progress");

        let set_poi: Value = serde_json::from_str(&svc.set_poi_json(
            "site_ro", "dock", 0.0, 0.0, 0.0, 0.0, false, "map", "{}",
        ))
        .unwrap();
        assert_eq!(set_poi["success"], false);
        assert_eq!(set_poi["reason_code"], "map_write_in_progress");

        let _ = fs::remove_dir_all(&tmp);
    }

    // Verifies save_edited_source copies non-empty poses.txt / trajectory.txt alongside no_go.json
    // and skips empty 0-byte trajectory files so mls_core fallback lookup is never shadowed.
    #[test]
    fn edited_map_preserves_trajectory() {
        let tmp = temp_dir("edit_preserve_traj");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        let src_pcd = tmp.join("source.pcd");
        write_binary_xyz_pcd_file(&src_pcd, &make_cloud(200)).unwrap();
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "import_pcd",
                "map_id": "traj_src",
                "source_path": src_pcd.to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true, "imp={imp}");

        let src_dir = store.map_path("traj_src").unwrap();
        let poses_body = "0.pcd 0.0 0.0 0.5 1 0 0 0\n1.pcd 1.0 0.0 0.5 1 0 0 0\n";
        let traj_body = "1000.0 0.0 0.0 0.5 0 0 0 1\n1001.0 1.0 0.0 0.5 0 0 0 1\n";
        fs::write(src_dir.join("poses.txt"), poses_body).unwrap();
        fs::write(src_dir.join("trajectory.txt"), traj_body).unwrap();
        fs::write(src_dir.join("no_go.json"), r#"{"regions":[]}"#).unwrap();
        let glass_body = r#"{"schema":"lingtu.glass.v1","frame_id":"map","barriers":[{"id":"g0","kind":"door","p0":[1,0],"p1":[1,1],"z_min":0.15,"z_max":1.6,"source":"manual"}]}"#;
        fs::write(src_dir.join("glass.json"), glass_body).unwrap();

        let edited: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "save_edited_source",
                "map_id": "traj_src",
                "new_map_id": "traj_edited",
                "operations": [{
                    "operation": "delete_inside",
                    "bounds": {
                        "min_x": 900.0, "min_y": 900.0, "min_z": 900.0,
                        "max_x": 901.0, "max_y": 901.0, "max_z": 901.0
                    }
                }]
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(edited["success"], true, "edited={edited}");

        let dst_dir = store.map_path("traj_edited").unwrap();
        assert_eq!(fs::read_to_string(dst_dir.join("poses.txt")).unwrap(), poses_body);
        assert_eq!(fs::read_to_string(dst_dir.join("trajectory.txt")).unwrap(), traj_body);
        assert_eq!(fs::read_to_string(dst_dir.join("no_go.json")).unwrap(), r#"{"regions":[]}"#);
        assert_eq!(fs::read_to_string(dst_dir.join("glass.json")).unwrap(), glass_body);

        // Empty 0-byte poses.txt must be skipped while non-empty trajectory.txt is still copied.
        fs::write(src_dir.join("poses.txt"), "").unwrap();
        let edited_empty_poses: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "save_edited_source",
                "map_id": "traj_src",
                "new_map_id": "traj_edited_fallback",
                "operations": [{
                    "operation": "voxel",
                    "voxel_size": 0.5
                }]
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(edited_empty_poses["success"], true, "resp={edited_empty_poses}");
        let dst_fb = store.map_path("traj_edited_fallback").unwrap();
        assert!(!dst_fb.join("poses.txt").exists());
        assert_eq!(fs::read_to_string(dst_fb.join("trajectory.txt")).unwrap(), traj_body);

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn glass_barriers_rpc_crud_and_epoch_bump() {
        let tmp = temp_dir("glass_rpc");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());
        let src = tmp.join("in.pcd");
        write_binary_xyz_pcd_file(
            &src,
            &[
                LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
                LtMapPointXyz { x: 2.0, y: 0.0, z: 0.0 },
            ],
        )
        .unwrap();
        let imp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "import_pcd", "map_id": "office", "source_path": src.to_string_lossy()}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true);

        let g0: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({"action": "get_glass_barriers", "map_id": "office"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(g0["success"], true);
        assert_eq!(g0["barriers"].as_array().unwrap().len(), 0);
        let ep0 = g0["content_epoch"].as_u64().unwrap();

        let s1: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_glass_barrier",
                "map_id": "office",
                "expected_content_epoch": ep0,
                "barrier_id": "front_0",
                "kind": "wall",
                "p0": [1.5, -1.0],
                "p1": [1.5, 1.0],
                "z_min": 0.15,
                "z_max": 1.60,
                "source": "manual"
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(s1["success"], true);
        let ep1 = s1["content_epoch"].as_u64().unwrap();
        assert!(ep1 > ep0);
        assert_eq!(s1["barriers"][0]["kind"], "wall");

        // Stale epoch must fail; fresh epoch toggles wall -> door.
        let stale: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_glass_barrier",
                "map_id": "office",
                "expected_content_epoch": ep0,
                "barrier_id": "front_0",
                "kind": "door",
                "p0": [1.5, -1.0],
                "p1": [1.5, 1.0],
                "z_min": 0.15,
                "z_max": 1.60
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(stale["reason_code"], "source_epoch_mismatch");

        let s2: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "set_glass_barrier",
                "map_id": "office",
                "expected_content_epoch": ep1,
                "barrier_id": "front_0",
                "kind": "door",
                "p0": [1.5, -1.0],
                "p1": [1.5, 1.0],
                "z_min": 0.15,
                "z_max": 1.60
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(s2["success"], true);
        let ep2 = s2["content_epoch"].as_u64().unwrap();
        assert_eq!(s2["barriers"][0]["kind"], "door");

        let del: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            None,
            &json!({
                "action": "delete_glass_barrier",
                "map_id": "office",
                "expected_content_epoch": ep2,
                "barrier_id": "front_0"
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(del["success"], true);
        assert_eq!(del["barriers"].as_array().unwrap().len(), 0);
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn map_audit_surfaces_in_list_active_and_health() {
        let tmp = temp_dir("audit_rpc");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());

        for name in ["audited_map", "legacy_map"] {
            let dir = store.root_dir().join(name);
            fs::create_dir_all(&dir).unwrap();
            write_binary_xyz_pcd_file(
                &dir.join("map.pcd"),
                &[
                    LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
                    LtMapPointXyz { x: 1.0, y: 0.0, z: 0.0 },
                ],
            )
            .unwrap();
            fs::write(dir.join(".content_epoch"), "1\n").unwrap();
            fs::write(dir.join("metadata.json"), r#"{"frame_id":"map"}"#).unwrap();
        }
        fs::write(
            store.root_dir().join("audited_map").join(MAP_AUDIT_FILENAME),
            r#"{"schema_version":"lingtu.map.audit.v1","status":"pass","label":"建图合格","issues":[],"repaired":false,"rolled_back":false,"point_count":2,"walkable_cells":2,"stair_cells":0,"detached_ghost_clusters":0,"detached_ghost_pts":0,"corridor_conflict_pts":0,"removed_ghost_pts":0,"sparse_hole_count":0,"struct_retention":1,"walkable_retention":1,"stair_retention":1,"elapsed_ms":3}"#,
        )
        .unwrap();
        fs::write(store.root_dir().join("active_map.txt"), "audited_map\n").unwrap();

        let listed: Value = serde_json::from_str(&svc.list_maps_json()).unwrap();
        let maps = listed["maps"].as_array().unwrap();
        let audited = maps.iter().find(|m| m["name"] == "audited_map").unwrap();
        assert_eq!(audited["audit"]["status"], "pass");
        assert_eq!(audited["audit"]["label"], "建图合格");
        assert_eq!(audited["health"]["audit_status"], "pass");
        assert_eq!(audited["health"]["audit_label"], "建图合格");
        assert_eq!(audited["record"]["health"]["audit_label"], "建图合格");

        let legacy = maps.iter().find(|m| m["name"] == "legacy_map").unwrap();
        assert!(legacy["audit"].is_null());
        assert!(legacy["health"].get("audit_status").is_none());

        let active: Value = serde_json::from_str(&svc.get_active_map_json()).unwrap();
        assert_eq!(active["audit"]["status"], "pass");
        assert_eq!(active["health"]["audit_label"], "建图合格");

        let health: Value = serde_json::from_str(&svc.get_health_json("audited_map")).unwrap();
        assert_eq!(health["health"]["audit_status"], "pass");
        assert_eq!(health["health"]["audit_label"], "建图合格");

        let _ = fs::remove_dir_all(&tmp);
    }

    // SaveMap RPC validates scene_type ("indoor" | "outdoor") and defaults omitted values to "indoor".
    #[test]
    fn save_map_rpc_scene_type_validation() {
        use crate::save_coord::SaveCoordinatorConfig;

        let tmp = temp_dir("save_scene_rpc");
        let store = MapStore::new(tmp.join("store")).unwrap();
        let svc = MapsService::new(store.clone());
        let mut sc = SaveCoordinator::new(store, SaveCoordinatorConfig::default());

        let def_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            Some(&mut sc),
            &json!({"action": "save_map", "request_id": "req-def", "map_id": "m_def"}).to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(def_resp["success"], true);
        assert_eq!(def_resp["status"]["scene_type"], "indoor");

        let out_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            Some(&mut sc),
            &json!({
                "action": "save_map",
                "request_id": "req-out",
                "map_id": "m_out",
                "scene_type": "outdoor"
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(out_resp["success"], true);
        assert_eq!(out_resp["status"]["scene_type"], "outdoor");

        let bad_resp: Value = serde_json::from_str(&dispatch_query_json(
            &svc,
            Some(&mut sc),
            &json!({
                "action": "save_map",
                "request_id": "req-bad",
                "map_id": "m_bad",
                "scene_type": "mars"
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(bad_resp["success"], false);
        assert_eq!(bad_resp["reason_code"], "invalid_scene_type");

        let _ = fs::remove_dir_all(&tmp);
    }
}
