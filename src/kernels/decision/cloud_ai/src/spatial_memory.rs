//! Pure-Rust persistent 3D spatial memory store and optional distillation trace logger.
//!
//! Anchors observed objects, signs, and viewpoints to metric 3D coordinates per map,
//! retains JPEG thumbnails for visual re-verification, tracks failure reasons and
//! dynamic relocation (`RetiredEmpty`), and persists atomically under `<maps_dir>/<map_id>/spatial_memory/`.

use std::collections::{HashMap, HashSet};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use parking_lot::RwLock;
use serde::{Deserialize, Serialize};
use serde_json::Value;

const MAX_SITES_PER_MAP: usize = 128;
const MAX_PATROL_KEYFRAMES_PER_MAP: usize = 48;
const MERGE_RADIUS_M: f64 = 1.20;
const MAX_FAILURE_REASONS: usize = 6;

pub const PATROL_KEYFRAME_LABEL: &str = "patrol_keyframe";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpatialSiteStatus {
    Active,
    RetiredEmpty,
    Blocked,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpatialSite {
    pub site_id: String,
    pub label: String,
    pub description: String,
    pub world_xyz: [f64; 3],
    /// Robot observation pose `[x, y, z, yaw_rad]` when last seen.
    pub viewpoint_pose: [f64; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub snapshot_file: Option<String>,
    pub hits: u32,
    pub status: SpatialSiteStatus,
    pub created_at: f64,
    pub last_seen_at: f64,
    #[serde(default)]
    pub failure_reasons: Vec<String>,
    /// Optional L2-normalized visual embedding (e.g. DINOv2 / CLIP) for visual recall.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub embedding: Option<Vec<f32>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MemoryQueryMatch {
    pub site: SpatialSite,
    pub score: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct MapMemoryFile {
    version: u32,
    map_id: String,
    sites: Vec<SpatialSite>,
}

/// Thread-safe per-map 3D spatial memory with atomic JSON + JPEG persistence.
pub struct SpatialMemoryStore {
    root_dir: PathBuf,
    maps: RwLock<HashMap<String, Vec<SpatialSite>>>,
}

impl SpatialMemoryStore {
    pub fn new(maps_root_dir: impl Into<PathBuf>) -> Self {
        Self {
            root_dir: maps_root_dir.into(),
            maps: RwLock::new(HashMap::new()),
        }
    }

    fn sanitize_map_id(raw: &str) -> String {
        let trimmed = raw.trim();
        let cleaned: String = trimmed
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.'))
            .collect();
        if cleaned.is_empty() || cleaned == "." || cleaned == ".." {
            "live".to_owned()
        } else {
            cleaned
        }
    }

    fn map_memory_dir(&self, map_id: &str) -> PathBuf {
        self.root_dir
            .join(Self::sanitize_map_id(map_id))
            .join("spatial_memory")
    }

    fn ensure_loaded(&self, map_key: &str) {
        if self.maps.read().contains_key(map_key) {
            return;
        }
        let path = self.map_memory_dir(map_key).join("sites.json");
        let loaded = fs::read(&path)
            .ok()
            .and_then(|bytes| serde_json::from_slice::<MapMemoryFile>(&bytes).ok())
            .map(|f| f.sites)
            .unwrap_or_default();
        self.maps.write().entry(map_key.to_owned()).or_insert(loaded);
    }

    fn persist_sites(&self, map_key: &str, sites: &[SpatialSite]) {
        let dir = self.map_memory_dir(map_key);
        if fs::create_dir_all(&dir).is_err() {
            return;
        }
        let doc = MapMemoryFile {
            version: 1,
            map_id: map_key.to_owned(),
            sites: sites.to_vec(),
        };
        let Ok(bytes) = serde_json::to_vec_pretty(&doc) else {
            return;
        };
        let tmp = dir.join(format!(".sites-{}.tmp", uuid::Uuid::new_v4().simple()));
        let dst = dir.join("sites.json");
        if fs::write(&tmp, bytes).is_ok() {
            let _ = fs::rename(&tmp, &dst);
        }
    }

    fn save_snapshot(&self, map_key: &str, site_id: &str, jpeg: &[u8]) -> Option<String> {
        if jpeg.is_empty() {
            return None;
        }
        let snap_dir = self.map_memory_dir(map_key).join("snapshots");
        fs::create_dir_all(&snap_dir).ok()?;
        let fname = format!("{site_id}.jpg");
        let tmp = snap_dir.join(format!(".{site_id}-{}.tmp", uuid::Uuid::new_v4().simple()));
        let dst = snap_dir.join(&fname);
        fs::write(&tmp, jpeg).ok()?;
        fs::rename(&tmp, &dst).ok()?;
        Some(format!("snapshots/{fname}"))
    }

    /// Record or merge a 3D-anchored sighting and optional JPEG thumbnail.
    pub fn record_sighting(
        &self,
        map_id: &str,
        label: &str,
        description: &str,
        world_xyz: [f64; 3],
        viewpoint_pose: [f64; 4],
        snapshot_jpeg: Option<&[u8]>,
    ) -> Result<SpatialSite, String> {
        let label_clean = label.trim();
        let desc_clean = description.trim();
        if label_clean.is_empty() && desc_clean.is_empty() {
            return Err("label or description is required".to_owned());
        }
        if !world_xyz.iter().all(|v| v.is_finite()) {
            return Err("world_xyz must be finite".to_owned());
        }
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let now = unix_now_s();
        let new_tokens = tokenize(&format!("{label_clean} {desc_clean}"));

        let (site, snapshot_sites) = {
            let mut guard = self.maps.write();
            let sites = guard.entry(map_key.clone()).or_default();

            let merge_idx = sites.iter().position(|s| {
                if s.status == SpatialSiteStatus::RetiredEmpty || s.label == PATROL_KEYFRAME_LABEL {
                    return false;
                }
                let d_xy = (s.world_xyz[0] - world_xyz[0]).hypot(s.world_xyz[1] - world_xyz[1]);
                let d_z = (s.world_xyz[2] - world_xyz[2]).abs();
                if d_xy > MERGE_RADIUS_M || d_z > 1.0 {
                    return false;
                }
                if !label_clean.is_empty() && s.label.eq_ignore_ascii_case(label_clean) {
                    return true;
                }
                let existing_tokens = tokenize(&format!("{} {}", s.label, s.description));
                token_overlap_ratio(&new_tokens, &existing_tokens) >= 0.35
                    || token_overlap_ratio(&existing_tokens, &new_tokens) >= 0.35
            });

            let updated = if let Some(idx) = merge_idx {
                let s = &mut sites[idx];
                let w = (s.hits as f64).min(8.0);
                for k in 0..3 {
                    s.world_xyz[k] = round3((s.world_xyz[k] * w + world_xyz[k]) / (w + 1.0));
                }
                s.viewpoint_pose = viewpoint_pose.map(round3);
                if desc_clean.len() > s.description.len() {
                    s.description = desc_clean.to_owned();
                }
                if !label_clean.is_empty() {
                    s.label = label_clean.to_owned();
                }
                s.hits = s.hits.saturating_add(1);
                s.status = SpatialSiteStatus::Active;
                s.last_seen_at = now;
                if let Some(jpeg) = snapshot_jpeg {
                    if let Some(rel) = self.save_snapshot(&map_key, &s.site_id, jpeg) {
                        s.snapshot_file = Some(rel);
                    }
                }
                s.clone()
            } else {
                let short = &uuid::Uuid::new_v4().simple().to_string()[..8];
                let site_id = format!("site-{short}");
                let snap_rel = snapshot_jpeg
                    .and_then(|jpeg| self.save_snapshot(&map_key, &site_id, jpeg));
                let entry = SpatialSite {
                    site_id,
                    label: if label_clean.is_empty() {
                        desc_clean.chars().take(32).collect()
                    } else {
                        label_clean.to_owned()
                    },
                    description: if desc_clean.is_empty() {
                        label_clean.to_owned()
                    } else {
                        desc_clean.to_owned()
                    },
                    world_xyz: world_xyz.map(round3),
                    viewpoint_pose: viewpoint_pose.map(round3),
                    snapshot_file: snap_rel,
                    hits: 1,
                    status: SpatialSiteStatus::Active,
                    created_at: now,
                    last_seen_at: now,
                    failure_reasons: Vec::new(),
                    embedding: None,
                };
                sites.push(entry.clone());
                if sites.len() > MAX_SITES_PER_MAP {
                    sites.sort_by(|a, b| b.last_seen_at.total_cmp(&a.last_seen_at));
                    sites.truncate(MAX_SITES_PER_MAP);
                }
                entry
            };
            (updated, sites.clone())
        };

        self.persist_sites(&map_key, &snapshot_sites);
        Ok(site)
    }

    /// Record a zero-API-cost patrol keyframe when the robot moves >= `min_dist_m` or turns
    /// >= `min_yaw_rad` from all active keyframes. Enables visual recall without LLM calls during patrol.
    pub fn record_patrol_keyframe(
        &self,
        map_id: &str,
        pose: [f64; 4],
        image_bytes: &[u8],
        min_dist_m: f64,
        min_yaw_rad: f64,
    ) -> Option<SpatialSite> {
        if image_bytes.is_empty() || !pose.iter().all(|v| v.is_finite()) {
            return None;
        }
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let now = unix_now_s();
        let dist_gate = min_dist_m.max(0.25);
        let yaw_gate = min_yaw_rad.max(0.15);

        let (entry, snapshot_sites) = {
            let mut guard = self.maps.write();
            let sites = guard.entry(map_key.clone()).or_default();

            let covered = sites.iter().any(|s| {
                s.status == SpatialSiteStatus::Active
                    && s.label == PATROL_KEYFRAME_LABEL
                    && (s.viewpoint_pose[0] - pose[0]).hypot(s.viewpoint_pose[1] - pose[1])
                        < dist_gate
                    && angle_diff_rad(s.viewpoint_pose[3], pose[3]) < yaw_gate
            });
            if covered {
                return None;
            }

            let short = &uuid::Uuid::new_v4().simple().to_string()[..8];
            let site_id = format!("kf-{short}");
            let snap_rel = self.save_snapshot(&map_key, &site_id, image_bytes)?;
            let entry = SpatialSite {
                site_id,
                label: PATROL_KEYFRAME_LABEL.to_owned(),
                description: format!(
                    "巡检关键帧 ({:.1}, {:.1}, yaw {:.0}°)",
                    pose[0],
                    pose[1],
                    pose[3].to_degrees()
                ),
                world_xyz: [round3(pose[0]), round3(pose[1]), round3(pose[2])],
                viewpoint_pose: pose.map(round3),
                snapshot_file: Some(snap_rel),
                hits: 1,
                status: SpatialSiteStatus::Active,
                created_at: now,
                last_seen_at: now,
                failure_reasons: Vec::new(),
                embedding: None,
            };
            sites.push(entry.clone());

            // Evict only oldest patrol keyframes above budget so labeled sites are preserved.
            let mut kf_indices: Vec<usize> = sites
                .iter()
                .enumerate()
                .filter(|(_, s)| s.label == PATROL_KEYFRAME_LABEL)
                .map(|(i, _)| i)
                .collect();
            if kf_indices.len() > MAX_PATROL_KEYFRAMES_PER_MAP {
                kf_indices.sort_by(|&a, &b| sites[a].last_seen_at.total_cmp(&sites[b].last_seen_at));
                let drop_n = kf_indices.len() - MAX_PATROL_KEYFRAMES_PER_MAP;
                let mut to_drop: Vec<usize> = kf_indices.into_iter().take(drop_n).collect();
                to_drop.sort_unstable_by(|a, b| b.cmp(a));
                for idx in to_drop {
                    sites.remove(idx);
                }
            }
            (entry, sites.clone())
        };

        self.persist_sites(&map_key, &snapshot_sites);
        Some(entry)
    }

    /// Attach or update a normalized visual feature embedding on an existing site.
    pub fn set_site_embedding(
        &self,
        map_id: &str,
        site_id: &str,
        embedding: Vec<f32>,
    ) -> Result<(), String> {
        if embedding.is_empty() || !embedding.iter().all(|v| v.is_finite()) {
            return Err("invalid embedding".to_owned());
        }
        let norm = embedding.iter().map(|v| (*v as f64) * (*v as f64)).sum::<f64>().sqrt();
        if norm <= 1e-8 {
            return Err("zero-norm embedding".to_owned());
        }
        let unit: Vec<f32> = embedding.into_iter().map(|v| (v as f64 / norm) as f32).collect();
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let all_sites = {
            let mut guard = self.maps.write();
            let sites = guard
                .get_mut(&map_key)
                .ok_or_else(|| format!("site '{site_id}' not found"))?;
            let site = sites
                .iter_mut()
                .find(|s| s.site_id == site_id)
                .ok_or_else(|| format!("site '{site_id}' not found"))?;
            site.embedding = Some(unit);
            sites.clone()
        };
        self.persist_sites(&map_key, &all_sites);
        Ok(())
    }

    /// Query by lexical text and/or visual embedding cosine similarity.
    pub fn query_with_embedding(
        &self,
        map_id: &str,
        query: &str,
        query_embedding: Option<&[f32]>,
        top_k: usize,
        include_retired: bool,
    ) -> Vec<MemoryQueryMatch> {
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let q_clean = query.trim();
        let q_tokens = tokenize(q_clean);
        let q_lc = q_clean.to_lowercase();
        let limit = top_k.clamp(1, 12);
        let now = unix_now_s();

        let guard = self.maps.read();
        let Some(sites) = guard.get(&map_key) else {
            return Vec::new();
        };

        let mut scored: Vec<MemoryQueryMatch> = sites
            .iter()
            .filter(|s| include_retired || s.status != SpatialSiteStatus::RetiredEmpty)
            .filter_map(|s| {
                let hay = format!("{} {}", s.label, s.description);
                let hay_lc = hay.to_lowercase();
                let s_tokens = tokenize(&hay);

                let lexical = if q_clean.is_empty() {
                    if query_embedding.is_some() { 0.0 } else { 0.5 }
                } else {
                    let overlap = token_overlap_ratio(&q_tokens, &s_tokens);
                    let label_lc = s.label.to_lowercase();
                    let exact_bonus = if (!q_lc.is_empty() && hay_lc.contains(&q_lc))
                        || (!label_lc.is_empty() && q_lc.contains(&label_lc))
                    {
                        0.45
                    } else {
                        0.0
                    };
                    (overlap + exact_bonus).min(1.5)
                };
                let visual = match (query_embedding, s.embedding.as_deref()) {
                    (Some(qe), Some(se)) => cosine_sim(qe, se).max(0.0),
                    _ => 0.0,
                };
                if (!q_clean.is_empty() || query_embedding.is_some())
                    && lexical < 0.22
                    && visual < 0.25
                {
                    return None;
                }
                let age_hours = ((now - s.last_seen_at).max(0.0)) / 3600.0;
                let recency = 1.0 / (1.0 + age_hours * 0.15);
                let hit_bonus = (s.hits as f64).min(5.0) * 0.05;
                let status_mult = match s.status {
                    SpatialSiteStatus::Active => 1.0,
                    SpatialSiteStatus::Blocked => 0.55,
                    SpatialSiteStatus::RetiredEmpty => 0.20,
                };
                let score = round3((lexical + visual * 1.2 + hit_bonus + recency * 0.20) * status_mult);
                Some(MemoryQueryMatch {
                    site: s.clone(),
                    score,
                })
            })
            .collect();

        scored.sort_by(|a, b| {
            b.score
                .total_cmp(&a.score)
                .then_with(|| b.site.last_seen_at.total_cmp(&a.site.last_seen_at))
        });
        if scored.is_empty() && !q_clean.is_empty() {
            // Fall back to recent active patrol keyframes so the cloud VLM can visually spot
            // an unlabelled object from earlier patrol imagery without blind re-exploration.
            let mut kfs: Vec<MemoryQueryMatch> = sites
                .iter()
                .filter(|s| {
                    s.status == SpatialSiteStatus::Active
                        && s.label == PATROL_KEYFRAME_LABEL
                        && s.snapshot_file.is_some()
                })
                .map(|s| MemoryQueryMatch {
                    site: s.clone(),
                    score: 0.15,
                })
                .collect();
            kfs.sort_by(|a, b| b.site.last_seen_at.total_cmp(&a.site.last_seen_at));
            kfs.truncate(limit.min(4));
            return kfs;
        }
        scored.truncate(limit);
        scored
    }

    /// Retrieve top-K matching 3D sites for a Chinese/English natural language query.
    pub fn query(
        &self,
        map_id: &str,
        query: &str,
        top_k: usize,
        include_retired: bool,
    ) -> Vec<MemoryQueryMatch> {
        self.query_with_embedding(map_id, query, None, top_k, include_retired)
    }

    /// Retire a site (e.g. target relocated / surface empty on arrival recheck) or mark blocked.
    pub fn update_site_status(
        &self,
        map_id: &str,
        site_id: &str,
        status: SpatialSiteStatus,
        reason: &str,
    ) -> Result<SpatialSite, String> {
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let reason_clean = reason.trim();
        let (updated, all_sites) = {
            let mut guard = self.maps.write();
            let sites = guard
                .get_mut(&map_key)
                .ok_or_else(|| format!("site '{site_id}' not found"))?;
            let site = sites
                .iter_mut()
                .find(|s| s.site_id == site_id)
                .ok_or_else(|| format!("site '{site_id}' not found"))?;
            site.status = status;
            if !reason_clean.is_empty() {
                site.failure_reasons.push(reason_clean.to_owned());
                if site.failure_reasons.len() > MAX_FAILURE_REASONS {
                    let excess = site.failure_reasons.len() - MAX_FAILURE_REASONS;
                    site.failure_reasons.drain(0..excess);
                }
            }
            (site.clone(), sites.clone())
        };
        self.persist_sites(&map_key, &all_sites);
        Ok(updated)
    }

    pub fn load_snapshot_jpeg(&self, map_id: &str, site_id: &str) -> Option<Vec<u8>> {
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let rel = {
            let guard = self.maps.read();
            guard
                .get(&map_key)?
                .iter()
                .find(|s| s.site_id == site_id)?
                .snapshot_file
                .clone()?
        };
        fs::read(self.map_memory_dir(&map_key).join(rel)).ok()
    }

    /// Compact summary of recent active sites for agent system prompt context.
    pub fn recent_summary(&self, map_id: &str, limit: usize) -> Vec<SpatialSite> {
        let map_key = Self::sanitize_map_id(map_id);
        self.ensure_loaded(&map_key);
        let guard = self.maps.read();
        let Some(sites) = guard.get(&map_key) else {
            return Vec::new();
        };
        let mut active: Vec<SpatialSite> = sites
            .iter()
            .filter(|s| s.status != SpatialSiteStatus::RetiredEmpty)
            .cloned()
            .collect();
        active.sort_by(|a, b| {
            let a_kf = a.label == PATROL_KEYFRAME_LABEL;
            let b_kf = b.label == PATROL_KEYFRAME_LABEL;
            a_kf.cmp(&b_kf)
                .then_with(|| b.last_seen_at.total_cmp(&a.last_seen_at))
        });
        active.truncate(limit);
        active
    }
}

fn angle_diff_rad(a: f64, b: f64) -> f64 {
    let mut d = (a - b) % std::f64::consts::TAU;
    if d > std::f64::consts::PI {
        d -= std::f64::consts::TAU;
    } else if d < -std::f64::consts::PI {
        d += std::f64::consts::TAU;
    }
    d.abs()
}

/// Optional JSONL distillation trace writer enabled by `LINGTU_NAV_TRACE_DIR`.
pub struct NavTraceLogger {
    trace_dir: PathBuf,
}

impl NavTraceLogger {
    pub fn from_env() -> Option<Self> {
        let raw = std::env::var("LINGTU_NAV_TRACE_DIR").ok()?;
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return None;
        }
        Some(Self {
            trace_dir: PathBuf::from(trimmed),
        })
    }

    pub fn new(trace_dir: impl AsRef<Path>) -> Self {
        Self {
            trace_dir: trace_dir.as_ref().to_path_buf(),
        }
    }

    pub fn append_record(&self, run_id: &str, record: &Value) {
        if fs::create_dir_all(&self.trace_dir).is_err() {
            return;
        }
        let safe_id: String = run_id
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-'))
            .take(64)
            .collect();
        let fname = if safe_id.is_empty() {
            "trace.jsonl".to_owned()
        } else {
            format!("{safe_id}.jsonl")
        };
        let path = self.trace_dir.join(fname);
        if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(path) {
            if let Ok(line) = serde_json::to_string(record) {
                let _ = writeln!(f, "{line}");
            }
        }
    }
}

fn tokenize(text: &str) -> HashSet<String> {
    let mut tokens = HashSet::new();
    let mut ascii_buf = String::new();
    let mut cjk_chars: Vec<char> = Vec::new();

    let flush_ascii = |buf: &mut String, out: &mut HashSet<String>| {
        if !buf.is_empty() {
            if buf.len() >= 2 {
                out.insert(buf.clone());
            }
            buf.clear();
        }
    };
    let flush_cjk = |chars: &mut Vec<char>, out: &mut HashSet<String>| {
        for &c in chars.iter() {
            if !is_cjk_stop_unigram(c) {
                out.insert(c.to_string());
            }
        }
        for pair in chars.windows(2) {
            let mut s = String::with_capacity(8);
            s.push(pair[0]);
            s.push(pair[1]);
            out.insert(s);
        }
        chars.clear();
    };

    for ch in text.chars() {
        if ch.is_ascii_alphanumeric() {
            flush_cjk(&mut cjk_chars, &mut tokens);
            ascii_buf.push(ch.to_ascii_lowercase());
        } else if is_cjk(ch) {
            flush_ascii(&mut ascii_buf, &mut tokens);
            cjk_chars.push(ch);
        } else {
            flush_ascii(&mut ascii_buf, &mut tokens);
            flush_cjk(&mut cjk_chars, &mut tokens);
        }
    }
    flush_ascii(&mut ascii_buf, &mut tokens);
    flush_cjk(&mut cjk_chars, &mut tokens);
    tokens
}

fn is_cjk(ch: char) -> bool {
    matches!(
        ch as u32,
        0x4E00..=0x9FFF | 0x3400..=0x4DBF | 0xF900..=0xFAFF
    )
}

fn is_cjk_stop_unigram(ch: char) -> bool {
    matches!(
        ch,
        '的' | '了' | '是' | '在' | '有' | '和' | '与' | '色' | '个' | '只' | '台' | '把'
            | '张' | '件' | '处' | '旁' | '边' | '前' | '后' | '左' | '右' | '上' | '下'
            | '里' | '中' | '外' | '那' | '这' | '一' | '两' | '近' | '远' | '面' | '子'
    )
}

fn token_weight(tok: &str) -> f64 {
    if tok.chars().count() >= 2 {
        2.0
    } else {
        0.6
    }
}

fn token_overlap_ratio(query: &HashSet<String>, doc: &HashSet<String>) -> f64 {
    if query.is_empty() || doc.is_empty() {
        return 0.0;
    }
    let total: f64 = query.iter().map(|t| token_weight(t)).sum();
    if total <= 1e-9 {
        return 0.0;
    }
    let hits: f64 = query
        .iter()
        .filter(|t| doc.contains(*t))
        .map(|t| token_weight(t))
        .sum();
    hits / total
}

fn cosine_sim(a: &[f32], b: &[f32]) -> f64 {
    if a.len() != b.len() || a.is_empty() {
        return 0.0;
    }
    let mut dot = 0.0_f64;
    let mut na = 0.0_f64;
    let mut nb = 0.0_f64;
    for (&x, &y) in a.iter().zip(b.iter()) {
        let xf = x as f64;
        let yf = y as f64;
        dot += xf * yf;
        na += xf * xf;
        nb += yf * yf;
    }
    let denom = (na * nb).sqrt();
    if denom <= 1e-12 {
        0.0
    } else {
        dot / denom
    }
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spatial_memory_merges_persists_queries_zh_en_and_retires_relocated() {
        let tmp = std::env::temp_dir().join(format!("lt_spmem_{}", uuid::Uuid::new_v4().simple()));
        let store = SpatialMemoryStore::new(&tmp);

        let s1 = store
            .record_sighting(
                "office_1f",
                "吧台椅",
                "粉色花瓶旁边的青绿色吧台椅",
                [4.2, -1.5, 0.6],
                [3.4, -1.5, 0.35, 0.0],
                Some(b"\xff\xd8\xff\xe0jpeg1"),
            )
            .expect("record 1");
        // Second sighting within 1.2 m merges into the same site.
        let s2 = store
            .record_sighting(
                "office_1f",
                "吧台椅",
                "粉色花瓶旁边的青绿色吧台椅，靠窗",
                [4.4, -1.4, 0.6],
                [3.5, -1.4, 0.35, 0.1],
                Some(b"\xff\xd8\xff\xe0jpeg2"),
            )
            .expect("record 2");
        assert_eq!(s1.site_id, s2.site_id);
        assert_eq!(s2.hits, 2);

        // Closeup re-sighting with exact same label but verbose summary still merges cleanly.
        let s2b = store
            .record_sighting(
                "office_1f",
                "吧台椅",
                "近景确认原位完全一致（像素数 208348，距离 0.78 米）",
                [4.45, -1.42, 0.6],
                [3.7, -1.42, 0.35, 0.05],
                Some(b"\xff\xd8\xff\xe0jpeg2"),
            )
            .expect("record 2b");
        assert_eq!(s1.site_id, s2b.site_id);
        assert_eq!(s2b.hits, 3);

        let _s3 = store
            .record_sighting(
                "office_1f",
                "digital piano",
                "black digital piano near lobby wall",
                [8.0, 2.0, 0.8],
                [7.0, 2.0, 0.35, 0.0],
                None,
            )
            .expect("record 3");

        // Reload in a fresh store instance to prove atomic persistence across restarts.
        let reloaded = SpatialMemoryStore::new(&tmp);
        let hits_zh = reloaded.query("office_1f", "粉色花瓶旁青绿色吧台椅", 3, false);
        assert_eq!(hits_zh.len(), 1);
        assert_eq!(hits_zh[0].site.site_id, s1.site_id);
        // Different Chinese color-adjective object sharing only stop-char '色' must NOT false-match.
        assert!(
            reloaded.query("office_1f", "红色消防栓", 3, false).is_empty(),
            "unrelated Chinese query sharing only stop-char '色' must not match"
        );
        assert_eq!(
            reloaded.load_snapshot_jpeg("office_1f", &s1.site_id).as_deref(),
            Some(b"\xff\xd8\xff\xe0jpeg2".as_slice())
        );

        let hits_en = reloaded.query("office_1f", "digital piano", 3, false);
        assert_eq!(hits_en.len(), 1);
        let piano_id = hits_en[0].site.site_id.clone();

        // Dynamic relocation: arrival recheck finds piano gone -> retire site.
        let retired = reloaded
            .update_site_status(
                "office_1f",
                &piano_id,
                SpatialSiteStatus::RetiredEmpty,
                "empty_on_arrival_recheck",
            )
            .expect("retire");
        assert_eq!(retired.status, SpatialSiteStatus::RetiredEmpty);
        assert!(reloaded.query("office_1f", "digital piano", 3, false).is_empty());
        assert_eq!(reloaded.query("office_1f", "digital piano", 3, true).len(), 1);

        // Zero-API-cost patrol keyframes dedup by pose and act as visual fallback for unlabelled queries.
        let kf1 = reloaded.record_patrol_keyframe(
            "office_1f",
            [1.0, 2.0, 0.35, 0.0],
            b"\x89PNG\r\n\x1a\nframe1",
            2.5,
            0.85,
        );
        assert!(kf1.is_some());
        // Within 2.5 m & 0.85 rad -> skipped.
        assert!(reloaded
            .record_patrol_keyframe(
                "office_1f",
                [1.8, 2.2, 0.35, 0.2],
                b"\x89PNG\r\n\x1a\nframe2",
                2.5,
                0.85,
            )
            .is_none());
        // Moved > 2.5 m -> captured.
        let kf2 = reloaded.record_patrol_keyframe(
            "office_1f",
            [5.0, 2.0, 0.35, 0.0],
            b"\x89PNG\r\n\x1a\nframe3",
            2.5,
            0.85,
        );
        assert!(kf2.is_some());
        let fallback = reloaded.query("office_1f", "咖啡机", 3, false);
        assert_eq!(fallback.len(), 2);
        assert_eq!(fallback[0].site.label, PATROL_KEYFRAME_LABEL);

        let _ = fs::remove_dir_all(&tmp);
    }
}
