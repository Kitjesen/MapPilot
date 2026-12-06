//! No-go regions, POI TSV store, and stair annotation CRUD endpoints.

use std::fs;
use std::path::Path;

use lingtu_map_core_rs::common::{parse_json, LtMapBounds};
use lingtu_map_core_rs::no_go::{
    parse_no_go_regions_json, serialize_no_go_regions_json, validate_no_go_region, NoGoRegion,
};
use lingtu_map_core_rs::pcd::load_pcd_file;
use lingtu_map_core_rs::stairs::{
    recognize_stair_geometry, serialize_stair_json, stair_from_json_val,
    LtMapStairRecognitionOptions, StairAnnotation, StairGeometry,
};
use serde_json::{json, Map, Value};

use crate::store::{write_text_atomic, MapLock, MapRecord};

use super::*;

impl MapsService {
    pub fn get_no_go_regions_json(&self, map_id: &str) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("get_no_go_regions", &e, "map_not_found"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "get-no-go") else {
            return failure_json(
                "get_no_go_regions",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("get_no_go_regions", &format!("map not found: {id}"), "map_not_found");
        };
        let path = dir.join(NO_GO_FILENAME);
        let regions = fs::read_to_string(&path)
            .ok()
            .and_then(|t| parse_no_go_regions_json(&t).ok())
            .unwrap_or_default();
        let doc: Value = serde_json::from_str(&serialize_no_go_regions_json(&regions))
            .unwrap_or_else(|_| json!({"regions": []}));
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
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

    pub fn set_no_go_region_json(
        &self,
        map_id: &str,
        region: NoGoRegion,
        expected_content_epoch: u64,
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("set_no_go_region", &e, "map_not_found"),
        };
        if let Err(e) = validate_no_go_region(
            &region.id,
            &region.label,
            &region.kind,
            region.min,
            region.max,
        ) {
            return failure_json("set_no_go_region", &e.message, "invalid_request");
        }
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "set-no-go") else {
            return failure_json(
                "set_no_go_region",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json("set_no_go_region", &format!("map not found: {id}"), "map_not_found");
        };
        if expected_content_epoch > 0 && expected_content_epoch != rec.content_epoch as u64 {
            return failure_json(
                "set_no_go_region",
                "map content epoch mismatch; reload before saving",
                "source_epoch_mismatch",
            );
        }
        let path = dir.join(NO_GO_FILENAME);
        let mut regions = fs::read_to_string(&path)
            .ok()
            .and_then(|t| parse_no_go_regions_json(&t).ok())
            .unwrap_or_default();
        regions.retain(|r| r.id != region.id);
        regions.push(region);
        let serialized = serialize_no_go_regions_json(&regions);
        if let Err(e) = write_text_atomic(&path, &serialized) {
            return failure_json("set_no_go_region", &e, "io_error");
        }
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("set_no_go_region", &e, "io_error"),
        };
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json("set_no_go_region", &e, "io_error");
        }
        let doc: Value = serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"regions": []}));
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        json!({
            "action": "set_no_go_region",
            "success": true,
            "schema": "lingtu.no_go.v1",
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": epoch,
            "regions": doc["regions"],
        })
        .to_string()
    }

    pub fn delete_no_go_region_json(
        &self,
        map_id: &str,
        region_id: &str,
        expected_content_epoch: u64,
    ) -> String {
        let (id, dir) = match self.resolve_map_dir(map_id) {
            Ok(v) => v,
            Err(e) => return failure_json("delete_no_go_region", &e, "map_not_found"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "delete-no-go") else {
            return failure_json(
                "delete_no_go_region",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
        };
        let Some(rec) = self.store.get_map_record(&id) else {
            return failure_json(
                "delete_no_go_region",
                &format!("map not found: {id}"),
                "map_not_found",
            );
        };
        if expected_content_epoch > 0 && expected_content_epoch != rec.content_epoch as u64 {
            return failure_json(
                "delete_no_go_region",
                "map content epoch mismatch; reload before deleting",
                "source_epoch_mismatch",
            );
        }
        let path = dir.join(NO_GO_FILENAME);
        let mut regions = fs::read_to_string(&path)
            .ok()
            .and_then(|t| parse_no_go_regions_json(&t).ok())
            .unwrap_or_default();
        let before = regions.len();
        regions.retain(|r| r.id != region_id);
        let removed = regions.len() < before;
        if !removed {
            return failure_json("delete_no_go_region", "region not found", "region_not_found");
        }
        let serialized = serialize_no_go_regions_json(&regions);
        if let Err(e) = write_text_atomic(&path, &serialized) {
            return failure_json("delete_no_go_region", &e, "io_error");
        }
        let epoch = match self.store.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => return failure_json("delete_no_go_region", &e, "io_error"),
        };
        if let Err(e) = write_text_atomic(&dir.join(".content_epoch"), &format!("{epoch}\n")) {
            return failure_json("delete_no_go_region", &e, "io_error");
        }
        let doc: Value = serde_json::from_str(&serialized).unwrap_or_else(|_| json!({"regions": []}));
        let frame_id = if rec.frame_id.is_empty() { "map" } else { rec.frame_id.as_str() };
        json!({
            "action": "delete_no_go_region",
            "success": true,
            "schema": "lingtu.no_go.v1",
            "map_id": id,
            "frame_id": frame_id,
            "content_epoch": epoch,
            "region_id": region_id,
            "regions": doc["regions"],
            "message": "deleted",
        })
        .to_string()
    }

    pub fn list_poi_json(&self, map_id: &str) -> String {
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("poi_list", "missing map name", "missing_map_name");
        }
        let id = match MapStore::normalize_map_id(&resolved) {
            Ok(id) => id,
            Err(e) => return failure_json("poi_list", &e, "invalid_map_name"),
        };
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "poi-list") else {
            return failure_json(
                "poi_list",
                &format!("map write in progress: {id}"),
                "map_write_in_progress",
            );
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
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("poi_set", "missing map name", "missing_map_name");
        }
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
        let id = match MapStore::normalize_map_id(&resolved) {
            Ok(id) => id,
            Err(e) => return failure_json("poi_set", &e, "invalid_map_name"),
        };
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
        let resolved = if map_id.is_empty() {
            self.store.active_map_id()
        } else {
            map_id.to_owned()
        };
        if resolved.is_empty() {
            return failure_json("poi_delete", "missing map name", "missing_map_name");
        }
        if name.is_empty() || !safe_tsv_field(name) {
            return failure_json("poi_delete", "invalid POI field", "invalid_poi");
        }
        let id = match MapStore::normalize_map_id(&resolved) {
            Ok(id) => id,
            Err(e) => return failure_json("poi_delete", &e, "invalid_map_name"),
        };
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
        let Some(_lock) = MapLock::try_acquire(self.store.root_dir(), &id, "stairs-list") else {
            return failure_json("list_stairs", "map write in progress", "map_write_in_progress");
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
