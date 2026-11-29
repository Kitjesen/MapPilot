#![forbid(unsafe_code)]

//! Semantic map binary loader and Zenoh `mapd` artifact resolver ported from
//! `src/localization/slam/cpp/semantic_map_client.{hpp,cpp}` and
//! `src/maps/cpp/semantic/store.cpp`.

use std::fs::{self, File};
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::BusSession;
use serde_json::{json, Value};

pub const SEMANTIC_MAP_ARTIFACT_FILENAME: &str = "semantic_map.bin";
pub const SEMANTIC_MAP_BINARY_SCHEMA_VERSION: u32 = 1;
pub const MAPS_QUERY_WIRE_KEY: &str = "rt/maps/query";

const MAGIC: [u8; 8] = *b"LTSEMAP\0";
const ENDIAN_MARKER: u32 = 0x0102_0304;
const HEADER_SIZE: u32 = 68;
const FNV_OFFSET: u64 = 14_695_981_039_346_656_037;
const FNV_PRIME: u64 = 1_099_511_628_211;
const MINIMUM_OCCUPANCY_PROBABILITY: f32 = 0.5;
const BYTES_PER_VOXEL: u64 = 3 * 4 + 14 * 4 + 3 * 4 + 2;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SemanticMapPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub label: u16,
    pub confidence: f32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SemanticMapSnapshot {
    pub generation: u64,
    pub frame_id: String,
    pub taxonomy: String,
    pub taxonomy_version: u32,
    pub points: Vec<SemanticMapPoint>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SemanticMapReadOptions {
    pub max_voxels: u64,
    pub max_body_bytes: u64,
}

impl Default for SemanticMapReadOptions {
    fn default() -> Self {
        Self {
            max_voxels: 2_000_000,
            max_body_bytes: 1024 * 1024 * 1024,
        }
    }
}

/// Complete SoA chunk layout matching `lingtu::maps::layers::SemanticMapChunk`
/// and `src/maps/cpp/semantic/store.cpp` byte-for-byte.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SemanticMapBinaryChunk {
    pub generation: u64,
    pub voxel_size_m: f32,
    pub frame_id: String,
    pub taxonomy: String,
    pub taxonomy_version: u32,
    pub index_x: Vec<i32>,
    pub index_y: Vec<i32>,
    pub index_z: Vec<i32>,
    pub center_x_m: Vec<f32>,
    pub center_y_m: Vec<f32>,
    pub center_z_m: Vec<f32>,
    pub occupancy_probability: Vec<f32>,
    pub hit_count: Vec<u32>,
    pub miss_count: Vec<u32>,
    pub point_count: Vec<u32>,
    pub mean_x_m: Vec<f32>,
    pub mean_y_m: Vec<f32>,
    pub mean_z_m: Vec<f32>,
    pub covariance_xx: Vec<f32>,
    pub covariance_xy: Vec<f32>,
    pub covariance_xz: Vec<f32>,
    pub covariance_yy: Vec<f32>,
    pub covariance_yz: Vec<f32>,
    pub covariance_zz: Vec<f32>,
    pub dominant_label: Vec<u16>,
    pub semantic_confidence: Vec<f32>,
}

impl SemanticMapBinaryChunk {
    pub fn len(&self) -> usize {
        self.center_x_m.len()
    }

    pub fn is_empty(&self) -> bool {
        self.center_x_m.is_empty()
    }

    fn validate(&self) -> Result<(), String> {
        if !(self.voxel_size_m > 0.0) {
            return Err("semantic map voxel_size_m must be positive".to_owned());
        }
        if self.generation == 0 || self.frame_id.is_empty() {
            return Err("semantic map requires a positive generation and frame_id".to_owned());
        }
        if self.taxonomy.is_empty() != (self.taxonomy_version == 0) {
            return Err(
                "semantic map taxonomy name/version must be present together".to_owned(),
            );
        }
        if self.frame_id.len() > u32::MAX as usize || self.taxonomy.len() > u32::MAX as usize {
            return Err("semantic map metadata strings are too large".to_owned());
        }
        let n = self.len();
        let lengths = [
            ("index_x", self.index_x.len()),
            ("index_y", self.index_y.len()),
            ("index_z", self.index_z.len()),
            ("center_x_m", self.center_x_m.len()),
            ("center_y_m", self.center_y_m.len()),
            ("center_z_m", self.center_z_m.len()),
            ("occupancy_probability", self.occupancy_probability.len()),
            ("hit_count", self.hit_count.len()),
            ("miss_count", self.miss_count.len()),
            ("point_count", self.point_count.len()),
            ("mean_x_m", self.mean_x_m.len()),
            ("mean_y_m", self.mean_y_m.len()),
            ("mean_z_m", self.mean_z_m.len()),
            ("covariance_xx", self.covariance_xx.len()),
            ("covariance_xy", self.covariance_xy.len()),
            ("covariance_xz", self.covariance_xz.len()),
            ("covariance_yy", self.covariance_yy.len()),
            ("covariance_yz", self.covariance_yz.len()),
            ("covariance_zz", self.covariance_zz.len()),
            ("dominant_label", self.dominant_label.len()),
            ("semantic_confidence", self.semantic_confidence.len()),
        ];
        for (name, len) in lengths {
            if len != n {
                return Err(format!("semantic map SoA field has inconsistent length: {name}"));
            }
        }
        Ok(())
    }
}

fn fnv1a_64(bytes: &[u8]) -> u64 {
    let mut hash = FNV_OFFSET;
    for &b in bytes {
        hash ^= b as u64;
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    hash
}

fn read_i32_vec(body: &[u8], cursor: &mut usize, count: usize) -> Result<Vec<i32>, String> {
    let bytes = count
        .checked_mul(4)
        .ok_or_else(|| "semantic map vector size overflow".to_owned())?;
    if *cursor > body.len() || bytes > body.len() - *cursor {
        return Err("semantic map binary payload is truncated".to_owned());
    }
    let slice = &body[*cursor..*cursor + bytes];
    *cursor += bytes;
    Ok(slice
        .chunks_exact(4)
        .map(|c| i32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect())
}

fn read_u32_vec(body: &[u8], cursor: &mut usize, count: usize) -> Result<Vec<u32>, String> {
    let bytes = count
        .checked_mul(4)
        .ok_or_else(|| "semantic map vector size overflow".to_owned())?;
    if *cursor > body.len() || bytes > body.len() - *cursor {
        return Err("semantic map binary payload is truncated".to_owned());
    }
    let slice = &body[*cursor..*cursor + bytes];
    *cursor += bytes;
    Ok(slice
        .chunks_exact(4)
        .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect())
}

fn read_f32_vec(body: &[u8], cursor: &mut usize, count: usize) -> Result<Vec<f32>, String> {
    let bytes = count
        .checked_mul(4)
        .ok_or_else(|| "semantic map vector size overflow".to_owned())?;
    if *cursor > body.len() || bytes > body.len() - *cursor {
        return Err("semantic map binary payload is truncated".to_owned());
    }
    let slice = &body[*cursor..*cursor + bytes];
    *cursor += bytes;
    Ok(slice
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect())
}

fn read_u16_vec(body: &[u8], cursor: &mut usize, count: usize) -> Result<Vec<u16>, String> {
    let bytes = count
        .checked_mul(2)
        .ok_or_else(|| "semantic map vector size overflow".to_owned())?;
    if *cursor > body.len() || bytes > body.len() - *cursor {
        return Err("semantic map binary payload is truncated".to_owned());
    }
    let slice = &body[*cursor..*cursor + bytes];
    *cursor += bytes;
    Ok(slice
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect())
}

pub fn read_semantic_map_binary(
    path: &Path,
    options: SemanticMapReadOptions,
) -> Result<SemanticMapBinaryChunk, String> {
    let file_size = fs::metadata(path)
        .map_err(|_| format!("failed to open semantic map binary: {}", path.display()))?
        .len();
    if file_size < HEADER_SIZE as u64 {
        return Err("semantic map binary is smaller than its header".to_owned());
    }
    let mut file = File::open(path)
        .map_err(|_| format!("failed to open semantic map binary: {}", path.display()))?;
    let mut hdr = [0u8; HEADER_SIZE as usize];
    file.read_exact(&mut hdr)
        .map_err(|_| "semantic map binary header is truncated".to_owned())?;

    if hdr[0..8] != MAGIC {
        return Err("semantic map binary magic mismatch".to_owned());
    }
    let schema_version = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
    if schema_version != SEMANTIC_MAP_BINARY_SCHEMA_VERSION {
        return Err("unsupported semantic map binary schema version".to_owned());
    }
    let endian_marker = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]);
    if endian_marker != ENDIAN_MARKER {
        return Err("unsupported semantic map binary endian marker".to_owned());
    }
    let header_size = u32::from_le_bytes([hdr[16], hdr[17], hdr[18], hdr[19]]);
    if header_size != HEADER_SIZE {
        return Err("unsupported semantic map binary header size".to_owned());
    }
    let frame_id_size = u32::from_le_bytes([hdr[20], hdr[21], hdr[22], hdr[23]]) as u64;
    let taxonomy_size = u32::from_le_bytes([hdr[24], hdr[25], hdr[26], hdr[27]]) as u64;
    let taxonomy_version = u32::from_le_bytes([hdr[28], hdr[29], hdr[30], hdr[31]]);
    let voxel_size_m = f32::from_le_bytes([hdr[32], hdr[33], hdr[34], hdr[35]]);
    let generation = u64::from_le_bytes([
        hdr[36], hdr[37], hdr[38], hdr[39], hdr[40], hdr[41], hdr[42], hdr[43],
    ]);
    let voxel_count = u64::from_le_bytes([
        hdr[44], hdr[45], hdr[46], hdr[47], hdr[48], hdr[49], hdr[50], hdr[51],
    ]);
    let body_size = u64::from_le_bytes([
        hdr[52], hdr[53], hdr[54], hdr[55], hdr[56], hdr[57], hdr[58], hdr[59],
    ]);
    let checksum = u64::from_le_bytes([
        hdr[60], hdr[61], hdr[62], hdr[63], hdr[64], hdr[65], hdr[66], hdr[67],
    ]);

    if !(voxel_size_m > 0.0) {
        return Err("semantic map binary voxel_size_m is invalid".to_owned());
    }
    if voxel_count > options.max_voxels {
        return Err("semantic map binary voxel count exceeds limit".to_owned());
    }
    if body_size > options.max_body_bytes {
        return Err("semantic map binary body exceeds limit".to_owned());
    }
    let payload_bytes = voxel_count
        .checked_mul(BYTES_PER_VOXEL)
        .ok_or_else(|| "semantic map binary voxel payload overflow".to_owned())?;
    let expected_body = frame_id_size
        .checked_add(taxonomy_size)
        .and_then(|v| v.checked_add(payload_bytes))
        .ok_or_else(|| "semantic map binary size overflow".to_owned())?;
    if body_size != expected_body {
        return Err("semantic map binary body size does not match header fields".to_owned());
    }
    let expected_file = (header_size as u64)
        .checked_add(body_size)
        .ok_or_else(|| "semantic map binary size overflow".to_owned())?;
    if file_size != expected_file {
        return Err("semantic map binary file size does not match header".to_owned());
    }

    let body_len = usize::try_from(body_size)
        .map_err(|_| "semantic map binary body exceeds addressable memory".to_owned())?;
    let mut body = vec![0u8; body_len];
    if !body.is_empty() {
        file.read_exact(&mut body)
            .map_err(|_| "semantic map binary payload is truncated".to_owned())?;
    }
    if fnv1a_64(&body) != checksum {
        return Err("semantic map binary checksum mismatch".to_owned());
    }

    let mut cursor = 0usize;
    let fid_len = frame_id_size as usize;
    let tax_len = taxonomy_size as usize;
    let frame_id = String::from_utf8_lossy(&body[cursor..cursor + fid_len]).into_owned();
    cursor += fid_len;
    let taxonomy = String::from_utf8_lossy(&body[cursor..cursor + tax_len]).into_owned();
    cursor += tax_len;

    let count = voxel_count as usize;
    let chunk = SemanticMapBinaryChunk {
        generation,
        voxel_size_m,
        frame_id,
        taxonomy,
        taxonomy_version,
        index_x: read_i32_vec(&body, &mut cursor, count)?,
        index_y: read_i32_vec(&body, &mut cursor, count)?,
        index_z: read_i32_vec(&body, &mut cursor, count)?,
        center_x_m: read_f32_vec(&body, &mut cursor, count)?,
        center_y_m: read_f32_vec(&body, &mut cursor, count)?,
        center_z_m: read_f32_vec(&body, &mut cursor, count)?,
        occupancy_probability: read_f32_vec(&body, &mut cursor, count)?,
        hit_count: read_u32_vec(&body, &mut cursor, count)?,
        miss_count: read_u32_vec(&body, &mut cursor, count)?,
        point_count: read_u32_vec(&body, &mut cursor, count)?,
        mean_x_m: read_f32_vec(&body, &mut cursor, count)?,
        mean_y_m: read_f32_vec(&body, &mut cursor, count)?,
        mean_z_m: read_f32_vec(&body, &mut cursor, count)?,
        covariance_xx: read_f32_vec(&body, &mut cursor, count)?,
        covariance_xy: read_f32_vec(&body, &mut cursor, count)?,
        covariance_xz: read_f32_vec(&body, &mut cursor, count)?,
        covariance_yy: read_f32_vec(&body, &mut cursor, count)?,
        covariance_yz: read_f32_vec(&body, &mut cursor, count)?,
        covariance_zz: read_f32_vec(&body, &mut cursor, count)?,
        dominant_label: read_u16_vec(&body, &mut cursor, count)?,
        semantic_confidence: read_f32_vec(&body, &mut cursor, count)?,
    };
    if cursor != body.len() {
        return Err("semantic map binary has trailing payload bytes".to_owned());
    }
    chunk.validate()?;
    Ok(chunk)
}

pub fn write_semantic_map_binary_atomic(
    path: &Path,
    chunk: &SemanticMapBinaryChunk,
) -> Result<(), String> {
    chunk.validate()?;
    let n = chunk.len() as u64;
    let payload_bytes = n
        .checked_mul(BYTES_PER_VOXEL)
        .ok_or_else(|| "semantic map binary voxel payload overflow".to_owned())?;
    let total_body = (chunk.frame_id.len() as u64)
        .checked_add(chunk.taxonomy.len() as u64)
        .and_then(|v| v.checked_add(payload_bytes))
        .ok_or_else(|| "semantic map binary size overflow".to_owned())?;

    let mut body = Vec::with_capacity(total_body as usize);
    body.extend_from_slice(chunk.frame_id.as_bytes());
    body.extend_from_slice(chunk.taxonomy.as_bytes());
    for v in &chunk.index_x {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.index_y {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.index_z {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.center_x_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.center_y_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.center_z_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.occupancy_probability {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.hit_count {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.miss_count {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.point_count {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.mean_x_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.mean_y_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.mean_z_m {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_xx {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_xy {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_xz {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_yy {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_yz {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.covariance_zz {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.dominant_label {
        body.extend_from_slice(&v.to_le_bytes());
    }
    for v in &chunk.semantic_confidence {
        body.extend_from_slice(&v.to_le_bytes());
    }

    let checksum = fnv1a_64(&body);
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create semantic map dir: {e}"))?;
        }
    }
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let tmp = path.with_file_name(format!(
        "{}.tmp.{stamp}",
        path.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(SEMANTIC_MAP_ARTIFACT_FILENAME)
    ));
    let write_res = File::create(&tmp).and_then(|file| {
        let mut w = BufWriter::new(file);
        w.write_all(&MAGIC)?;
        w.write_all(&SEMANTIC_MAP_BINARY_SCHEMA_VERSION.to_le_bytes())?;
        w.write_all(&ENDIAN_MARKER.to_le_bytes())?;
        w.write_all(&HEADER_SIZE.to_le_bytes())?;
        w.write_all(&(chunk.frame_id.len() as u32).to_le_bytes())?;
        w.write_all(&(chunk.taxonomy.len() as u32).to_le_bytes())?;
        w.write_all(&chunk.taxonomy_version.to_le_bytes())?;
        w.write_all(&chunk.voxel_size_m.to_le_bytes())?;
        w.write_all(&chunk.generation.to_le_bytes())?;
        w.write_all(&(chunk.len() as u64).to_le_bytes())?;
        w.write_all(&(body.len() as u64).to_le_bytes())?;
        w.write_all(&checksum.to_le_bytes())?;
        w.write_all(&body)?;
        w.flush()
    });
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        return Err(format!("failed to write semantic map temp file: {err}"));
    }
    if fs::rename(&tmp, path).is_err() {
        let _ = fs::remove_file(path);
        if let Err(err) = fs::rename(&tmp, path) {
            let _ = fs::remove_file(&tmp);
            return Err(format!("failed to atomically replace semantic map: {err}"));
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SemanticMapClient;

impl SemanticMapClient {
    pub fn new() -> Self {
        Self
    }

    pub fn available(&self) -> bool {
        true
    }

    /// Load a semantic map snapshot directly from a local `semantic_map.bin` file.
    pub fn load(&self, path: &Path) -> Result<SemanticMapSnapshot, String> {
        let chunk = read_semantic_map_binary(path, SemanticMapReadOptions::default())
            .map_err(|e| format!("semantic_map_open_failed: {e}"))?;

        let mut loaded = SemanticMapSnapshot {
            generation: chunk.generation,
            frame_id: chunk.frame_id.clone(),
            taxonomy: chunk.taxonomy.clone(),
            taxonomy_version: chunk.taxonomy_version,
            points: Vec::with_capacity(chunk.len()),
        };

        let mut has_occupied_voxel = false;
        for index in 0..chunk.len() {
            if chunk.occupancy_probability[index] < MINIMUM_OCCUPANCY_PROBABILITY {
                continue;
            }
            has_occupied_voxel = true;
            let has_mean = chunk.point_count[index] > 0;
            let x = if has_mean {
                chunk.mean_x_m[index]
            } else {
                chunk.center_x_m[index]
            };
            let y = if has_mean {
                chunk.mean_y_m[index]
            } else {
                chunk.center_y_m[index]
            };
            let z = if has_mean {
                chunk.mean_z_m[index]
            } else {
                chunk.center_z_m[index]
            };
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            loaded.points.push(SemanticMapPoint {
                x,
                y,
                z,
                label: chunk.dominant_label[index],
                confidence: chunk.semantic_confidence[index],
            });
        }

        if loaded.points.is_empty() {
            return Err(if has_occupied_voxel {
                "semantic_map_has_no_finite_points".to_owned()
            } else {
                "semantic_map_has_no_occupied_voxels".to_owned()
            });
        }
        Ok(loaded)
    }

    /// Resolve a map's `semantic_map.bin` artifact path from `mapd` over Zenoh
    /// (`rt/maps/query` with `action = "open_artifact"`, `capability = "semantic"`).
    pub fn query_artifact_path_zenoh(
        &self,
        session: &BusSession,
        map_id: &str,
        timeout_ms: u64,
    ) -> Result<PathBuf, String> {
        let req = json!({
            "action": "open_artifact",
            "map_id": map_id,
            "capability": "semantic",
        })
        .to_string();
        let querier = session
            .declare_querier(MAPS_QUERY_WIRE_KEY, timeout_ms.max(1))
            .map_err(|e| format!("semantic_map_query_failed: {e}"))?;
        let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(1));
        while !querier.has_matching_queryables() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(15));
        }
        let reply = loop {
            if Instant::now() >= deadline && !querier.has_matching_queryables() {
                return Err("semantic_map_query_timeout".to_owned());
            }
            match querier
                .get(req.as_bytes())
                .map_err(|e| format!("semantic_map_query_failed: {e}"))?
            {
                Some(bytes) => break bytes,
                None if Instant::now() < deadline => {
                    thread::sleep(Duration::from_millis(25));
                }
                None => return Err("semantic_map_query_timeout".to_owned()),
            }
        };
        let parsed: Value = serde_json::from_slice(&reply)
            .map_err(|e| format!("semantic_map_query_invalid_json: {e}"))?;
        if parsed.get("success").and_then(Value::as_bool) != Some(true) {
            let msg = parsed
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("artifact_not_found");
            return Err(format!("semantic_map_query_rejected: {msg}"));
        }
        let path = parsed
            .get("artifact")
            .and_then(|a| a.get("path"))
            .and_then(Value::as_str)
            .filter(|p| !p.is_empty())
            .ok_or_else(|| "semantic_map_query_missing_path".to_owned())?;
        Ok(PathBuf::from(path))
    }

    /// Resolve the semantic map artifact via `lingtu_zenoh_bus` and load its snapshot.
    pub fn load_from_mapd(
        &self,
        session: &BusSession,
        map_id: &str,
        timeout_ms: u64,
    ) -> Result<SemanticMapSnapshot, String> {
        let path = self.query_artifact_path_zenoh(session, map_id, timeout_ms)?;
        self.load(&path)
    }
}

#[cfg(test)]
mod tests {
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

    fn append_voxel(
        chunk: &mut SemanticMapBinaryChunk,
        index: i32,
        occupancy_probability: f32,
        x: f32,
        y: f32,
        z: f32,
        point_count: u32,
    ) {
        chunk.index_x.push(index);
        chunk.index_y.push(0);
        chunk.index_z.push(0);
        chunk.center_x_m.push(x + 0.01);
        chunk.center_y_m.push(y + 0.01);
        chunk.center_z_m.push(z + 0.01);
        chunk.occupancy_probability.push(occupancy_probability);
        chunk.hit_count.push(1);
        chunk.miss_count.push(0);
        chunk.point_count.push(point_count);
        chunk.mean_x_m.push(x);
        chunk.mean_y_m.push(y);
        chunk.mean_z_m.push(z);
        chunk.covariance_xx.push(0.0);
        chunk.covariance_xy.push(0.0);
        chunk.covariance_xz.push(0.0);
        chunk.covariance_yy.push(0.0);
        chunk.covariance_yz.push(0.0);
        chunk.covariance_zz.push(0.0);
        chunk.dominant_label.push((100 + index) as u16);
        chunk.semantic_confidence.push(0.75);
    }

    fn make_test_semantic_map() -> SemanticMapBinaryChunk {
        let mut chunk = SemanticMapBinaryChunk {
            generation: 17,
            voxel_size_m: 0.2,
            frame_id: "map".to_owned(),
            taxonomy: "lingtu-test".to_owned(),
            taxonomy_version: 3,
            ..SemanticMapBinaryChunk::default()
        };
        for index in 0..32 {
            let x = (index % 8) as f32 * 0.5;
            let y = (index / 8) as f32 * 0.5;
            append_voxel(
                &mut chunk,
                index,
                0.8,
                x,
                y,
                0.2,
                if index == 31 { 0 } else { 1 },
            );
        }
        // Below occupancy threshold (0.49 < 0.50).
        append_voxel(&mut chunk, 32, 0.49, 10.0, 0.0, 0.0, 1);
        // Occupied but non-finite mean.
        append_voxel(&mut chunk, 33, 0.8, f32::NAN, 0.0, 0.0, 1);
        chunk
    }

    #[test]
    fn matches_cpp_semantic_client_occupancy_and_finite_filtering() {
        let dir = temp_dir("lingtu-sem-map");
        let semantic_path = dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME);
        write_semantic_map_binary_atomic(&semantic_path, &make_test_semantic_map())
            .expect("write semantic binary");

        let client = SemanticMapClient::new();
        assert!(client.available());
        let snapshot = client.load(&semantic_path).expect("load semantic snapshot");
        assert_eq!(snapshot.generation, 17);
        assert_eq!(snapshot.frame_id, "map");
        assert_eq!(snapshot.taxonomy, "lingtu-test");
        assert_eq!(snapshot.taxonomy_version, 3);
        assert_eq!(snapshot.points.len(), 32);
        assert_eq!(snapshot.points[0].label, 100);
        assert!((snapshot.points[0].confidence - 0.75).abs() < 1e-6);
        // Voxel 31 had point_count == 0, so it falls back to voxel center (+0.01).
        let last = snapshot.points.last().unwrap();
        assert!((last.x - 3.51).abs() < 1e-6);
        assert!((last.y - 1.51).abs() < 1e-6);
        assert!((last.z - 0.21).abs() < 1e-6);

        // Corrupt checksum / truncated file must fail cleanly.
        fs::write(&semantic_path, b"broken").unwrap();
        let err = client.load(&semantic_path).unwrap_err();
        assert!(err.starts_with("semantic_map_open_failed:"));

        // No occupied voxels error matches C++ contract.
        let mut unoccupied = SemanticMapBinaryChunk {
            generation: 1,
            voxel_size_m: 0.2,
            frame_id: "map".to_owned(),
            taxonomy: "t".to_owned(),
            taxonomy_version: 1,
            ..SemanticMapBinaryChunk::default()
        };
        append_voxel(&mut unoccupied, 0, 0.2, 1.0, 2.0, 3.0, 1);
        write_semantic_map_binary_atomic(&semantic_path, &unoccupied).unwrap();
        assert_eq!(
            client.load(&semantic_path).unwrap_err(),
            "semantic_map_has_no_occupied_voxels"
        );

        // Occupied but non-finite points error matches C++ contract.
        let mut non_finite = SemanticMapBinaryChunk {
            generation: 1,
            voxel_size_m: 0.2,
            frame_id: "map".to_owned(),
            taxonomy: "t".to_owned(),
            taxonomy_version: 1,
            ..SemanticMapBinaryChunk::default()
        };
        append_voxel(&mut non_finite, 0, 0.9, f32::NAN, 0.0, 0.0, 1);
        write_semantic_map_binary_atomic(&semantic_path, &non_finite).unwrap();
        assert_eq!(
            client.load(&semantic_path).unwrap_err(),
            "semantic_map_has_no_finite_points"
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn zenoh_query_resolves_and_loads_semantic_map() {
        let dir = temp_dir("lingtu-sem-zenoh");
        let semantic_path = dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME);
        write_semantic_map_binary_atomic(&semantic_path, &make_test_semantic_map()).unwrap();

        let domain_id = 300 + ((std::process::id() % 150) as i32);
        let server = BusSession::open(domain_id, None).expect("open server zenoh session");
        let served_path = semantic_path.to_string_lossy().into_owned();
        let _queryable = server
            .declare_queryable(MAPS_QUERY_WIRE_KEY, move |_key, payload| {
                let req: Value = serde_json::from_slice(payload)
                    .map_err(|e| format!("bad request json: {e}"))?;
                if req.get("action").and_then(Value::as_str) == Some("open_artifact")
                    && req.get("map_id").and_then(Value::as_str) == Some("warehouse")
                    && req.get("capability").and_then(Value::as_str) == Some("semantic")
                {
                    Ok(json!({
                        "action": "open_artifact",
                        "success": true,
                        "artifact": {
                            "path": served_path,
                            "filename": SEMANTIC_MAP_ARTIFACT_FILENAME,
                        }
                    })
                    .to_string()
                    .into_bytes())
                } else {
                    Ok(json!({
                        "action": "open_artifact",
                        "success": false,
                        "message": "artifact_not_found"
                    })
                    .to_string()
                    .into_bytes())
                }
            })
            .expect("declare queryable");

        let client_session = BusSession::open(domain_id, None).expect("open client zenoh session");
        let client = SemanticMapClient::new();
        let snapshot = client
            .load_from_mapd(&client_session, "warehouse", 3000)
            .expect("load semantic map over zenoh");
        assert_eq!(snapshot.generation, 17);
        assert_eq!(snapshot.points.len(), 32);

        let missing_err = client
            .load_from_mapd(&client_session, "unknown_map", 3000)
            .unwrap_err();
        assert!(missing_err.contains("semantic_map_query_rejected"));

        let _ = fs::remove_dir_all(&dir);
    }
}
