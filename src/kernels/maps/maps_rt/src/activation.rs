//! Map activation coordinator, v3 Base64URL activation token codec, and Zenoh wire mapping.
//!
//! Wire-compatible with C++ `src/maps/cpp/mapd/activation.cpp` so pure-Rust `lingtu-mapctl`
//! interoperates transparently with both C++ `mapd` and pure-Rust `mapd`.

use std::fmt::Write as _;

use lingtu_zenoh_bus::generated::messages as msg;

use crate::save_coord::{ensure_preview_pcd, PREVIEW_MAX_POINTS};
use crate::store::{ArtifactType, MapLock, MapStore};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActivationOperation {
    Stage,
    Restore,
    Verify,
    Clear,
}

impl ActivationOperation {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Stage => "stage",
            Self::Restore => "restore",
            Self::Verify => "verify",
            Self::Clear => "clear",
        }
    }

    pub fn to_wire(self) -> msg::MapActivationOperation {
        match self {
            Self::Stage => msg::MapActivationOperation::MapActivationStage,
            Self::Restore => msg::MapActivationOperation::MapActivationRestore,
            Self::Verify => msg::MapActivationOperation::MapActivationVerify,
            Self::Clear => msg::MapActivationOperation::MapActivationClear,
        }
    }

    pub fn from_wire(op: msg::MapActivationOperation) -> Self {
        match op {
            msg::MapActivationOperation::MapActivationStage => Self::Stage,
            msg::MapActivationOperation::MapActivationRestore => Self::Restore,
            msg::MapActivationOperation::MapActivationVerify => Self::Verify,
            msg::MapActivationOperation::MapActivationClear => Self::Clear,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct ArtifactIdentity {
    pub artifact_type: String,
    pub uri: String,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapIdentity {
    pub present: bool,
    pub map_id: String,
    pub content_epoch: i64,
    pub frame_id: String,
    pub artifacts: Vec<ArtifactIdentity>,
}

impl MapIdentity {
    pub fn is_canonical(&self) -> bool {
        if !self.present {
            return self.map_id.is_empty()
                && self.content_epoch == 0
                && self.frame_id.is_empty()
                && self.artifacts.is_empty();
        }
        if self.map_id.is_empty()
            || self.content_epoch <= 0
            || self.frame_id.is_empty()
            || self.artifacts.is_empty()
        {
            return false;
        }
        self.artifacts
            .iter()
            .all(|a| !a.artifact_type.is_empty() && !a.uri.is_empty())
    }

    pub fn to_wire(&self) -> msg::MapIdentity {
        msg::MapIdentity {
            present: self.present,
            map_id: self.map_id.clone(),
            content_epoch: self.content_epoch,
            frame_id: self.frame_id.clone(),
            artifacts: self
                .artifacts
                .iter()
                .map(|a| msg::MapArtifactIdentity {
                    r#type: a.artifact_type.clone(),
                    uri: a.uri.clone(),
                })
                .collect(),
        }
    }

    pub fn from_wire(w: &msg::MapIdentity) -> Result<Self, String> {
        if w.artifacts.len() > 32 {
            return Err("mapd returned a malformed map identity".into());
        }
        Ok(Self {
            present: w.present,
            map_id: w.map_id.clone(),
            content_epoch: w.content_epoch,
            frame_id: w.frame_id.clone(),
            artifacts: w
                .artifacts
                .iter()
                .map(|a| ArtifactIdentity {
                    artifact_type: a.r#type.clone(),
                    uri: a.uri.clone(),
                })
                .collect(),
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ActivationRequest {
    pub request_id: String,
    pub operation: ActivationOperation,
    pub target: MapIdentity,
    pub previous: MapIdentity,
    pub caller: String,
    pub reason: String,
}

impl ActivationRequest {
    pub fn to_wire(&self) -> msg::MapActivationRequest {
        msg::MapActivationRequest {
            request_id: self.request_id.clone(),
            operation: self.operation.to_wire(),
            target: self.target.to_wire(),
            previous: self.previous.to_wire(),
            caller: self.caller.clone(),
            reason: self.reason.clone(),
        }
    }

    pub fn from_wire(w: &msg::MapActivationRequest) -> Result<Self, String> {
        Ok(Self {
            request_id: w.request_id.clone(),
            operation: ActivationOperation::from_wire(w.operation),
            target: MapIdentity::from_wire(&w.target)?,
            previous: MapIdentity::from_wire(&w.previous)?,
            caller: w.caller.clone(),
            reason: w.reason.clone(),
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ActivationResult {
    pub request_id: String,
    pub operation: ActivationOperation,
    pub accepted: bool,
    pub message: String,
    pub changed: bool,
    pub target: MapIdentity,
    pub previous: MapIdentity,
    pub active: MapIdentity,
    pub producer_boot_id: String,
}

impl ActivationResult {
    pub fn to_wire(&self) -> msg::MapActivationAck {
        msg::MapActivationAck {
            request_id: self.request_id.clone(),
            operation: self.operation.to_wire(),
            accepted: self.accepted,
            message: self.message.clone(),
            changed: self.changed,
            target: self.target.to_wire(),
            previous: self.previous.to_wire(),
            active: self.active.to_wire(),
            producer_boot_id: self.producer_boot_id.clone(),
        }
    }

    pub fn from_wire(w: &msg::MapActivationAck) -> Result<Self, String> {
        Ok(Self {
            request_id: w.request_id.clone(),
            operation: ActivationOperation::from_wire(w.operation),
            accepted: w.accepted,
            message: w.message.clone(),
            changed: w.changed,
            target: MapIdentity::from_wire(&w.target)?,
            previous: MapIdentity::from_wire(&w.previous)?,
            active: MapIdentity::from_wire(&w.active)?,
            producer_boot_id: w.producer_boot_id.clone(),
        })
    }
}

fn identity_mismatch_field(actual: &MapIdentity, requested: &MapIdentity) -> &'static str {
    if actual.present != requested.present {
        "present"
    } else if actual.map_id != requested.map_id {
        "map_id"
    } else if actual.content_epoch != requested.content_epoch {
        "content_epoch"
    } else if actual.frame_id != requested.frame_id {
        "frame_id"
    } else if actual.artifacts != requested.artifacts {
        "artifacts"
    } else {
        "unknown"
    }
}

// ---------------------------------------------------------------------------
// Base64URL v3.LTMAP3 activation token codec (matches C++ activation.cpp)
// ---------------------------------------------------------------------------

fn append_str(out: &mut Vec<u8>, s: &str) -> Result<(), String> {
    let len = u32::try_from(s.len()).map_err(|_| "activation token field is too large")?;
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(s.as_bytes());
    Ok(())
}

fn append_identity(out: &mut Vec<u8>, id: &MapIdentity) -> Result<(), String> {
    out.push(if id.present { 1 } else { 0 });
    if !id.present {
        return Ok(());
    }
    append_str(out, &id.map_id)?;
    out.extend_from_slice(&id.content_epoch.to_be_bytes());
    append_str(out, &id.frame_id)?;
    let count =
        u32::try_from(id.artifacts.len()).map_err(|_| "activation token has too many artifacts")?;
    out.extend_from_slice(&count.to_be_bytes());
    for art in &id.artifacts {
        append_str(out, &art.artifact_type)?;
        append_str(out, &art.uri)?;
    }
    Ok(())
}

fn read_u32_be(input: &[u8], off: &mut usize) -> Result<u32, String> {
    if input.len().saturating_sub(*off) < 4 {
        return Err("activation token payload is truncated".into());
    }
    let val = u32::from_be_bytes([input[*off], input[*off + 1], input[*off + 2], input[*off + 3]]);
    *off += 4;
    Ok(val)
}

fn read_i64_be(input: &[u8], off: &mut usize) -> Result<i64, String> {
    if input.len().saturating_sub(*off) < 8 {
        return Err("activation token payload is truncated".into());
    }
    let bytes: [u8; 8] = input[*off..*off + 8].try_into().unwrap();
    *off += 8;
    Ok(i64::from_be_bytes(bytes))
}

fn read_str(input: &[u8], off: &mut usize) -> Result<String, String> {
    const MAX_FIELD: usize = 64 * 1024;
    let len = read_u32_be(input, off)? as usize;
    if len > MAX_FIELD || input.len().saturating_sub(*off) < len {
        return Err("activation token string is invalid".into());
    }
    let s = std::str::from_utf8(&input[*off..*off + len])
        .map_err(|_| "activation token string is not UTF-8")?
        .to_owned();
    *off += len;
    Ok(s)
}

fn read_identity(input: &[u8], off: &mut usize) -> Result<MapIdentity, String> {
    if *off >= input.len() {
        return Err("activation token payload is truncated".into());
    }
    let present = input[*off];
    *off += 1;
    if present > 1 {
        return Err("activation token presence flag is invalid".into());
    }
    if present == 0 {
        return Ok(MapIdentity::default());
    }
    let map_id = read_str(input, off)?;
    let content_epoch = read_i64_be(input, off)?;
    let frame_id = read_str(input, off)?;
    let count = read_u32_be(input, off)?;
    if count > 32 {
        return Err("activation token has too many artifacts".into());
    }
    let mut artifacts = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let artifact_type = read_str(input, off)?;
        let uri = read_str(input, off)?;
        artifacts.push(ArtifactIdentity { artifact_type, uri });
    }
    Ok(MapIdentity {
        present: true,
        map_id,
        content_epoch,
        frame_id,
        artifacts,
    })
}

fn base64url_encode(input: &[u8]) -> String {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    let mut out = String::with_capacity((input.len() * 4).div_ceil(3));
    let mut buf: u32 = 0;
    let mut bits: i32 = 0;
    for &b in input {
        buf = (buf << 8) | (b as u32);
        bits += 8;
        while bits >= 6 {
            bits -= 6;
            out.push(ALPHABET[((buf >> bits) & 0x3f) as usize] as char);
        }
    }
    if bits > 0 {
        out.push(ALPHABET[((buf << (6 - bits)) & 0x3f) as usize] as char);
    }
    out
}

fn base64url_decode(input: &str) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(input.len() * 3 / 4);
    let mut buf: u32 = 0;
    let mut bits: i32 = 0;
    for ch in input.bytes() {
        let val = match ch {
            b'A'..=b'Z' => (ch - b'A') as u32,
            b'a'..=b'z' => (ch - b'a' + 26) as u32,
            b'0'..=b'9' => (ch - b'0' + 52) as u32,
            b'-' => 62,
            b'_' => 63,
            _ => return Err("activation token payload is not base64url".into()),
        };
        buf = (buf << 6) | val;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push(((buf >> bits) & 0xff) as u8);
        }
    }
    if bits > 0 && (buf & ((1u32 << bits) - 1)) != 0 {
        return Err("activation token payload has non-zero padding".into());
    }
    Ok(out)
}

pub fn encode_activation_token(
    target: &MapIdentity,
    previous: &MapIdentity,
) -> Result<String, String> {
    if !target.present || !target.is_canonical() {
        return Err("target_identity_invalid".into());
    }
    if !previous.is_canonical() {
        return Err("previous_identity_invalid".into());
    }
    let mut payload = Vec::with_capacity(128);
    payload.extend_from_slice(b"LTMAP3");
    append_identity(&mut payload, target)?;
    append_identity(&mut payload, previous)?;
    Ok(format!("v3.{}", base64url_encode(&payload)))
}

pub fn decode_activation_token(token: &str) -> Result<(MapIdentity, MapIdentity), String> {
    let encoded = token
        .strip_prefix("v3.")
        .ok_or_else(|| "activation token version is unsupported".to_owned())?;
    let payload = base64url_decode(encoded)?;
    if payload.len() < 6 || &payload[..6] != b"LTMAP3" {
        return Err("activation token magic is invalid".into());
    }
    let mut off = 6usize;
    let target = read_identity(&payload, &mut off)?;
    let previous = read_identity(&payload, &mut off)?;
    if off != payload.len() {
        return Err("activation token payload has trailing data".into());
    }
    if !target.present || !target.is_canonical() {
        return Err("target_identity_invalid".into());
    }
    if !previous.is_canonical() {
        return Err("previous_identity_invalid".into());
    }
    Ok((target, previous))
}

// ---------------------------------------------------------------------------
// ActivationCoordinator
// ---------------------------------------------------------------------------

pub struct ActivationCoordinator {
    store: MapStore,
    staged_identity: MapIdentity,
}

impl ActivationCoordinator {
    pub fn new(store: MapStore) -> Self {
        let mut coord = Self {
            store,
            staged_identity: MapIdentity::default(),
        };
        let active_id = coord.store.active_map_id();
        if !active_id.is_empty() {
            coord.staged_identity = coord.identity_for(&active_id);
        }
        coord
    }

    pub fn store(&self) -> &MapStore {
        &self.store
    }

    pub fn identity_for(&self, map_id: &str) -> MapIdentity {
        let Some(record) = self.store.get_map_record(map_id) else {
            return MapIdentity::default();
        };
        let mut artifacts: Vec<ArtifactIdentity> = record
            .artifacts
            .iter()
            .map(|a| ArtifactIdentity {
                artifact_type: artifact_identity_type(a.artifact_type).to_owned(),
                uri: a.uri.clone(),
            })
            .collect();
        artifacts.sort();
        MapIdentity {
            present: true,
            map_id: record.map_id,
            content_epoch: record.content_epoch,
            frame_id: record.frame_id,
            artifacts,
        }
    }

    pub fn active_identity(&mut self) -> MapIdentity {
        let map_id = self.store.active_map_id();
        if map_id.is_empty() {
            self.staged_identity = MapIdentity::default();
            return MapIdentity::default();
        }
        // Always refresh from the store so online edits (no-go/stairs/metadata)
        // immediately advance `content_epoch` instead of returning a stale cached identity.
        self.staged_identity = self.identity_for(&map_id);
        self.staged_identity.clone()
    }

    pub fn prepare_stage(&mut self, map_id: &str) -> Result<ActivationRequest, String> {
        let target = self.identity_for(map_id);
        self.store
            .validate_active_state()
            .map_err(|e| format!("previous_identity_invalid:{e}"))?;
        let previous = self.active_identity();
        if !target.present || !target.is_canonical() {
            return Err("target_identity_invalid".into());
        }
        if !previous.is_canonical() {
            return Err("previous_identity_invalid".into());
        }
        Ok(ActivationRequest {
            request_id: String::new(),
            operation: ActivationOperation::Stage,
            target,
            previous,
            caller: String::new(),
            reason: String::new(),
        })
    }

    pub fn prepare_clear(&mut self) -> Result<ActivationRequest, String> {
        self.store
            .validate_active_state()
            .map_err(|e| format!("previous_identity_invalid:{e}"))?;
        let previous = self.active_identity();
        if !previous.is_canonical() {
            return Err("previous_identity_invalid".into());
        }
        Ok(ActivationRequest {
            request_id: String::new(),
            operation: ActivationOperation::Clear,
            target: MapIdentity::default(),
            previous,
            caller: String::new(),
            reason: String::new(),
        })
    }

    fn reject(&mut self, req: &ActivationRequest, message: impl Into<String>) -> ActivationResult {
        ActivationResult {
            request_id: req.request_id.clone(),
            operation: req.operation,
            accepted: false,
            message: message.into(),
            changed: false,
            target: req.target.clone(),
            previous: req.previous.clone(),
            active: self.active_identity(),
            producer_boot_id: String::new(),
        }
    }

    pub fn execute(&mut self, req: &ActivationRequest) -> ActivationResult {
        if req.request_id.is_empty() {
            return self.reject(req, "invalid_request_id");
        }
        if !req.target.is_canonical() {
            return self.reject(req, "invalid_target_identity");
        }
        if req.target.present && !MapStore::is_valid_map_id(&req.target.map_id) {
            return self.reject(req, "invalid_target_map_id");
        }
        if !req.previous.is_canonical() {
            return self.reject(req, "invalid_previous_identity");
        }
        if req.previous.present && !MapStore::is_valid_map_id(&req.previous.map_id) {
            return self.reject(req, "invalid_previous_map_id");
        }
        match req.operation {
            ActivationOperation::Stage => self.stage(req),
            ActivationOperation::Restore => self.restore(req),
            ActivationOperation::Verify => self.verify(req),
            ActivationOperation::Clear => self.clear(req),
        }
    }

    fn stage(&mut self, req: &ActivationRequest) -> ActivationResult {
        if !req.target.present {
            return self.reject(req, "target_identity_required");
        }
        let Some(_lock) =
            MapLock::try_acquire(self.store.root_dir(), &req.target.map_id, "map-activation-stage")
        else {
            return self.reject(req, "target_map_write_in_progress");
        };
        let actual_target = self.identity_for(&req.target.map_id);
        if actual_target != req.target {
            return self.reject(
                req,
                format!(
                    "target_identity_mismatch:{}",
                    identity_mismatch_field(&actual_target, &req.target)
                ),
            );
        }
        let actual_previous = self.active_identity();
        if actual_previous != req.previous {
            return self.reject(
                req,
                format!(
                    "previous_identity_mismatch:{}",
                    identity_mismatch_field(&actual_previous, &req.previous)
                ),
            );
        }
        if actual_previous == actual_target {
            if let Ok(map_dir) = self.store.map_path(&req.target.map_id) {
                spawn_preview_backfill_if_needed(map_dir);
            }
            return ActivationResult {
                request_id: req.request_id.clone(),
                operation: req.operation,
                accepted: true,
                message: "already_staged".into(),
                changed: false,
                target: actual_target.clone(),
                previous: actual_previous,
                active: actual_target,
                producer_boot_id: String::new(),
            };
        }
        let check = self.store.check_map_activation_unlocked(&req.target.map_id, true);
        if !check.ok {
            let mut msg = "artifact_gate_failed".to_owned();
            for b in &check.blockers {
                msg.push(':');
                msg.push_str(b);
            }
            return self.reject(req, msg);
        }
        let expected_active = if req.previous.present {
            req.previous.map_id.as_str()
        } else {
            ""
        };
        if let Err(err) = self
            .store
            .set_active_map_unlocked(&req.target.map_id, false, Some(expected_active))
        {
            return self.reject(req, format!("stage_failed:{err}"));
        }
        self.staged_identity = actual_target.clone();
        if let Ok(map_dir) = self.store.map_path(&req.target.map_id) {
            spawn_preview_backfill_if_needed(map_dir);
        }
        let active = self.active_identity();
        if active != actual_target {
            return self.reject(req, "stage_postcondition_failed");
        }
        ActivationResult {
            request_id: req.request_id.clone(),
            operation: req.operation,
            accepted: true,
            message: "staged".into(),
            changed: true,
            target: actual_target,
            previous: actual_previous,
            active,
            producer_boot_id: String::new(),
        }
    }

    fn restore(&mut self, req: &ActivationRequest) -> ActivationResult {
        if !req.target.present {
            return self.reject(req, "staged_target_identity_required");
        }
        let active_before = self.active_identity();
        if active_before == req.previous {
            return ActivationResult {
                request_id: req.request_id.clone(),
                operation: req.operation,
                accepted: true,
                message: "already_restored".into(),
                changed: false,
                target: req.target.clone(),
                previous: req.previous.clone(),
                active: active_before,
                producer_boot_id: String::new(),
            };
        }
        if active_before != req.target {
            return self.reject(req, "stale_rollback");
        }
        if !req.previous.present {
            if let Err(err) = self.store.clear_active_map(Some(&req.target.map_id)) {
                return self.reject(req, format!("restore_failed:{err}"));
            }
            self.staged_identity = MapIdentity::default();
        } else {
            let Some(_lock) = MapLock::try_acquire(
                self.store.root_dir(),
                &req.previous.map_id,
                "map-activation-restore",
            ) else {
                return self.reject(req, "previous_map_write_in_progress");
            };
            let actual_previous = self.identity_for(&req.previous.map_id);
            if actual_previous != req.previous {
                return self.reject(req, "previous_identity_mismatch");
            }
            if let Err(err) = self.store.set_active_map_unlocked(
                &req.previous.map_id,
                true,
                Some(&req.target.map_id),
            ) {
                return self.reject(req, format!("restore_failed:{err}"));
            }
            self.staged_identity = req.previous.clone();
        }
        let active = self.active_identity();
        if active != req.previous {
            return self.reject(req, "restore_postcondition_failed");
        }
        ActivationResult {
            request_id: req.request_id.clone(),
            operation: req.operation,
            accepted: true,
            message: "restored".into(),
            changed: true,
            target: req.target.clone(),
            previous: req.previous.clone(),
            active,
            producer_boot_id: String::new(),
        }
    }

    fn verify(&mut self, req: &ActivationRequest) -> ActivationResult {
        if !req.target.present {
            return self.reject(req, "target_identity_required");
        }
        let active = self.active_identity();
        if active != req.target {
            return self.reject(req, "active_identity_mismatch");
        }
        let check = self.store.check_map_activation(&req.target.map_id, true);
        if !check.ok {
            let mut msg = "artifact_gate_failed".to_owned();
            for b in &check.blockers {
                msg.push(':');
                msg.push_str(b);
            }
            return self.reject(req, msg);
        }
        let verified = self.active_identity();
        if verified != req.target {
            return self.reject(req, "active_identity_changed_during_verify");
        }
        ActivationResult {
            request_id: req.request_id.clone(),
            operation: req.operation,
            accepted: true,
            message: "verified".into(),
            changed: false,
            target: verified.clone(),
            previous: req.previous.clone(),
            active: verified,
            producer_boot_id: String::new(),
        }
    }

    fn clear(&mut self, req: &ActivationRequest) -> ActivationResult {
        if req.target.present {
            return self.reject(req, "clear_target_must_be_absent");
        }
        let actual_previous = self.active_identity();
        if actual_previous != req.previous {
            return self.reject(
                req,
                format!(
                    "previous_identity_mismatch:{}",
                    identity_mismatch_field(&actual_previous, &req.previous)
                ),
            );
        }
        if !actual_previous.present {
            return ActivationResult {
                request_id: req.request_id.clone(),
                operation: req.operation,
                accepted: true,
                message: "already_cleared".into(),
                changed: false,
                target: MapIdentity::default(),
                previous: actual_previous,
                active: MapIdentity::default(),
                producer_boot_id: String::new(),
            };
        }
        if let Err(err) = self.store.clear_active_map(Some(&req.previous.map_id)) {
            return self.reject(req, format!("clear_failed:{err}"));
        }
        self.staged_identity = MapIdentity::default();
        let active = self.active_identity();
        if active.present {
            return self.reject(req, "clear_postcondition_failed");
        }
        ActivationResult {
            request_id: req.request_id.clone(),
            operation: req.operation,
            accepted: true,
            message: "cleared".into(),
            changed: true,
            target: MapIdentity::default(),
            previous: actual_previous,
            active,
            producer_boot_id: String::new(),
        }
    }
}

fn spawn_preview_backfill_if_needed(map_dir: std::path::PathBuf) {
    let map_pcd = map_dir.join("map.pcd");
    let Ok(map_meta) = std::fs::metadata(&map_pcd) else {
        return;
    };
    if map_meta.len() <= (PREVIEW_MAX_POINTS as u64) * 12 {
        return;
    }
    let preview_path = map_dir.join("preview.pcd");
    if let Ok(prev_meta) = std::fs::metadata(&preview_path) {
        if prev_meta.len() > 0 {
            if let (Ok(map_m), Ok(prev_m)) = (map_meta.modified(), prev_meta.modified()) {
                if prev_m >= map_m {
                    return;
                }
            }
        }
    }
    let _ = std::thread::Builder::new()
        .name("lt-preview-backfill".into())
        .spawn(move || {
            let _ = ensure_preview_pcd(&map_dir);
        });
}

fn artifact_identity_type(kind: ArtifactType) -> &'static str {
    match kind {
        ArtifactType::PointCloud => "pointcloud",
        ArtifactType::Occupancy2D => "occupancy2d",
        ArtifactType::Octomap3D => "octomap3d",
        ArtifactType::Esdf => "esdf",
        ArtifactType::Traversability => "traversability",
        ArtifactType::Semantic => "semantic",
    }
}

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

fn append_identity_json(out: &mut String, id: &MapIdentity) {
    let _ = write!(
        out,
        "{{\"present\":{},\"map_id\":\"{}\",\"content_epoch\":{},\"frame_id\":\"{}\",\"artifacts\":[",
        if id.present { "true" } else { "false" },
        escape_json(&id.map_id),
        id.content_epoch,
        escape_json(&id.frame_id),
    );
    for (idx, art) in id.artifacts.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"type\":\"{}\",\"uri\":\"{}\"}}",
            escape_json(&art.artifact_type),
            escape_json(&art.uri),
        );
    }
    out.push_str("]}");
}

pub fn format_activation_result_json(
    result: &ActivationResult,
    operation_name: &str,
    include_token: bool,
) -> String {
    let op = if operation_name.is_empty() {
        result.operation.as_str()
    } else {
        operation_name
    };
    let token = if include_token
        && result.operation == ActivationOperation::Stage
        && result.accepted
    {
        encode_activation_token(&result.target, &result.previous).unwrap_or_default()
    } else {
        String::new()
    };
    let mut out = String::with_capacity(512);
    let _ = write!(
        out,
        "{{\"schema_version\":\"lingtu.map_activation.v2\",\"request_id\":\"{}\",\"operation\":\"{}\",\"accepted\":{},\"message\":\"{}\",\"changed\":{},\"producer_boot_id\":\"{}\",\"activation_token\":\"{}\",\"target\":",
        escape_json(&result.request_id),
        escape_json(op),
        if result.accepted { "true" } else { "false" },
        escape_json(&result.message),
        if result.changed { "true" } else { "false" },
        escape_json(&result.producer_boot_id),
        escape_json(&token),
    );
    append_identity_json(&mut out, &result.target);
    out.push_str(",\"previous\":");
    append_identity_json(&mut out, &result.previous);
    out.push_str(",\"active\":");
    append_identity_json(&mut out, &result.active);
    out.push('}');
    out
}
