//! Pure-Rust Zenoh `Queryable` RPC service (`rt/maps/query`).

mod annotations;
mod dispatch;
mod edits;

#[cfg(test)]
mod tests;

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::{
    load_pcd_file, load_pcd_sampled_file, read_pcd_declared_point_count,
};
use lingtu_map_core_rs::surface::{
    LtMapSurfaceBuildOptions, LtMapSurfacePreviewOptions, SurfaceIndex,
};
use serde_json::{json, Map, Value};

use crate::store::{
    ArtifactCheck, MapArtifact, MapLock, MapRecord, MapState, MapStore, ValidationOptions,
};

pub use self::dispatch::{dispatch_query_json, dispatch_query_json_shared};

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

fn health_value(record: &MapRecord, activation_ready: bool) -> Value {
    let has_planning = !record.artifacts.is_empty();
    let blockers: Vec<&str> = if has_planning {
        Vec::new()
    } else {
        vec!["no_runtime_planning_artifact"]
    };
    json!({
        "schema_version": "map.health.v3",
        "state": "unknown",
        "runtime_health_state": "unknown",
        "activation_ready": activation_ready,
        "blockers": blockers,
    })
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

pub struct MapsService {
    store: MapStore,
}

impl MapsService {
    pub fn new(store: MapStore) -> Self {
        Self { store }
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
        let ready = self.store.check_map_activation(&id, false).ok;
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
            let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "list-maps-snapshot")
            else {
                return failure_json("list", "map state changed while reading", "map_snapshot_busy");
            };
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
        let ready = self.store.check_map_activation(&id, false).ok;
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
        let ready = self.store.check_map_activation(&active, false).ok;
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
        let ready = self.store.check_map_activation(&resolved, false).ok;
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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "get-map-points") else {
            return failure_json(
                "get_map_points",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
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
            Ok(j) => j,
            Err(e) => failure_json("get_surface_map", &e.message, "surface_preview_failed"),
        }
    }

    pub(super) fn resolve_map_dir(&self, map_id: &str) -> Result<(String, std::path::PathBuf), String> {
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
}
