#![forbid(unsafe_code)]

//! Post-SaveMap blind quality self-audit and safe auto-repair (`map_audit.json`).
//!
//! Evaluates a saved 3D point cloud (and optional walked trajectory) without
//! ground truth, excises only verified detached mid-air ghosts and walked-corridor
//! floating specks while guarding ground, stairs, walls, and ceilings, and rolls
//! back cleanly if any structural/walkable/stair retention gate fails.

use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::Instant;

use lingtu_map_io::common::{
    fast_floor_i32, fast_map_with_capacity, fast_set_with_capacity, format_f64_json,
    json_escape_into, parse_json, FastHashMap, FastHashSet, LtMapPointXyz, MapError, MapResult,
};

pub const MAP_AUDIT_FILENAME: &str = "map_audit.json";
pub const MAP_AUDIT_SCHEMA_VERSION: &str = "lingtu.map.audit.v1";

// User-facing short Chinese conclusions (2-6 chars, zero internal jargon).
pub const LABEL_PASS: &str = "建图合格";
pub const LABEL_REPAIRED: &str = "已自动修复";
pub const LABEL_SPARSE_HOLE: &str = "存在空洞";
pub const LABEL_GHOSTS_REMAIN: &str = "残影偏多";
pub const LABEL_SPARSE_CLOUD: &str = "点云稀疏";
pub const LABEL_MISSING_GNSS: &str = "缺少定位";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SceneType {
    #[default]
    Indoor,
    Outdoor,
}

impl SceneType {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Indoor => "indoor",
            Self::Outdoor => "outdoor",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim() {
            "indoor" => Some(Self::Indoor),
            "outdoor" => Some(Self::Outdoor),
            _ => None,
        }
    }
}

// Blind repair safety gates aligned with offline benchmark validation.
pub const GATE_MIN_STRUCT_RETENTION: f64 = 0.94;
pub const GATE_MIN_WALKABLE_RETENTION: f64 = 0.965;
pub const GATE_MIN_STAIR_RETENTION: f64 = 0.96;
pub const GATE_MAX_REMOVED_FRAC: f64 = 0.15;

const COORD_LIMIT: i64 = 1 << 19;
const COORD_BIAS: i64 = 1 << 19;

const WALK_CELL_XY: f32 = 0.25;
const WALK_Z_BIN: f32 = 0.15;
const WALK_MAX_SLAB_H: f32 = 0.60;
const WALK_MIN_LAYER_SEP_M: f32 = 1.90;
const WALK_STAIR_MIN_DZ: f32 = 0.08;
const WALK_STAIR_MAX_DZ: f32 = 0.32;
const WALK_MATCH_Z_TOL: f32 = 0.20;

const STRUCT_VOX_M: f32 = 0.20;

const GHOST_VOX_M: f32 = 0.12;
const GHOST_MIN_DZ: f32 = 0.25;
const GHOST_MAX_DZ: f32 = 1.85;
const GHOST_STAIR_MIN_DZ: f32 = 0.30;
const GHOST_MAX_VOXELS: usize = 95;
const GHOST_MAX_XY_SPAN: f32 = 1.25;
const GHOST_ANCHOR_CLEAR_M: f32 = 0.25;

const CORRIDOR_XY_R: f32 = 0.32;
const CORRIDOR_MIN_DZ: f32 = 0.22;
const CORRIDOR_STAIR_MIN_DZ: f32 = 0.28;
const CORRIDOR_MAX_ABOVE_POSE: f32 = 0.25;
const CORRIDOR_MAX_DZ: f32 = 1.65;
const CORRIDOR_MAX_COMP_VOXELS: usize = 120;
const CORRIDOR_MAX_XY_SPAN: f32 = 1.40;
const CORRIDOR_WALL_CLEAR_M: f32 = 0.20;

const HOLE_RADIUS_M: f32 = 0.45;
const HOLE_SAMPLE_STEP_M: f32 = 0.25;
const HOLE_MERGE_DIST_M: f32 = 1.00;
const SPARSE_MIN_POINTS: u64 = 200;
const SPARSE_LOW_POINTS: u64 = 1000;
const SPARSE_MIN_WALK_CELLS: u64 = 4;

static TMP_AUDIT_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AuditStatus {
    Pass,
    Repaired,
    Warn,
}

impl AuditStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Repaired => "repaired",
            Self::Warn => "warn",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim() {
            "pass" => Some(Self::Pass),
            "repaired" => Some(Self::Repaired),
            "warn" => Some(Self::Warn),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MapAuditReport {
    pub schema_version: String,
    pub scene_type: String,
    pub status: AuditStatus,
    pub label: String,
    pub issues: Vec<String>,
    pub point_count: u64,
    pub walkable_cells: u64,
    pub stair_cells: u64,
    pub detached_ghost_clusters: u64,
    pub detached_ghost_pts: u64,
    pub corridor_conflict_pts: u64,
    pub removed_ghost_pts: u64,
    pub sparse_hole_count: u64,
    pub struct_retention: f64,
    pub walkable_retention: f64,
    pub stair_retention: f64,
    pub elapsed_ms: u64,
    pub repaired: bool,
    pub rolled_back: bool,
}

impl MapAuditReport {
    /// Applies scene-specific audit rules: outdoor maps without valid `georef.json`
    /// or GNSS fixes warn with `LABEL_MISSING_GNSS` ("缺少定位"); indoor maps stay unaffected.
    pub fn apply_scene_context(&mut self, scene_type: SceneType, has_valid_gnss: bool) {
        self.scene_type = scene_type.as_str().to_owned();
        if scene_type == SceneType::Outdoor && !has_valid_gnss {
            if !self.issues.iter().any(|s| s == LABEL_MISSING_GNSS) {
                self.issues.push(LABEL_MISSING_GNSS.to_owned());
            }
            if self.status != AuditStatus::Warn {
                self.status = AuditStatus::Warn;
                self.label = LABEL_MISSING_GNSS.to_owned();
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RepairGateResult {
    pub passed: bool,
    pub removed_pts: u64,
    pub removed_frac: f64,
    pub struct_retention: f64,
    pub walkable_retention: f64,
    pub stair_retention: f64,
}

#[derive(Clone, Copy, Debug)]
struct WalkCell {
    cx: i32,
    cy: i32,
    z: f32,
    is_stair: bool,
}

// Precomputed 32-neighbor offsets (dx^2 + dy^2 + dz^2 <= 4 at 0.12 m -> <= 0.24 m),
// ordered by ascending squared distance for fast early hits.
const BFS_OFFSETS_32: [(i32, i32, i32); 32] = [
    // d2 = 1 (6 face neighbors)
    (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1),
    // d2 = 2 (12 edge neighbors)
    (1, 1, 0), (1, -1, 0), (-1, 1, 0), (-1, -1, 0),
    (1, 0, 1), (1, 0, -1), (-1, 0, 1), (-1, 0, -1),
    (0, 1, 1), (0, 1, -1), (0, -1, 1), (0, -1, -1),
    // d2 = 3 (8 corner neighbors)
    (1, 1, 1), (1, 1, -1), (1, -1, 1), (1, -1, -1),
    (-1, 1, 1), (-1, 1, -1), (-1, -1, 1), (-1, -1, -1),
    // d2 = 4 (6 axial 2-step neighbors)
    (2, 0, 0), (-2, 0, 0), (0, 2, 0), (0, -2, 0), (0, 0, 2), (0, 0, -2),
];

// Additional offsets with 5 <= d2 <= 6 (48 offsets) for anchor clearance check (<= 0.25 m).
const ANCHOR_EXTRA_OFFSETS_48: [(i32, i32, i32); 48] = [
    // d2 = 5 (24 offsets: permutations of (±2, ±1, 0))
    (2, 1, 0), (2, -1, 0), (-2, 1, 0), (-2, -1, 0),
    (1, 2, 0), (1, -2, 0), (-1, 2, 0), (-1, -2, 0),
    (2, 0, 1), (2, 0, -1), (-2, 0, 1), (-2, 0, -1),
    (1, 0, 2), (1, 0, -2), (-1, 0, 2), (-1, 0, -2),
    (0, 2, 1), (0, 2, -1), (0, -2, 1), (0, -2, -1),
    (0, 1, 2), (0, 1, -2), (0, -1, 2), (0, -1, -2),
    // d2 = 6 (24 offsets: permutations of (±2, ±1, ±1))
    (2, 1, 1), (2, 1, -1), (2, -1, 1), (2, -1, -1),
    (-2, 1, 1), (-2, 1, -1), (-2, -1, 1), (-2, -1, -1),
    (1, 2, 1), (1, 2, -1), (1, -2, 1), (1, -2, -1),
    (-1, 2, 1), (-1, 2, -1), (-1, -2, 1), (-1, -2, -1),
    (1, 1, 2), (1, 1, -2), (1, -1, 2), (1, -1, -2),
    (-1, 1, 2), (-1, 1, -2), (-1, -1, 2), (-1, -1, -2),
];

const AUDIT_SHARDS: usize = 16;

#[inline(always)]
fn xy_shard(cx: i32, cy: i32) -> usize {
    (pack_xy(cx, cy).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 60) as usize
}

#[inline(always)]
fn vox_shard(key: u64) -> usize {
    (key.wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 60) as usize
}

#[inline(always)]
fn offset_delta(dx: i32, dy: i32, dz: i32) -> i64 {
    ((dx as i64) << 42) + ((dy as i64) << 21) + (dz as i64)
}

struct WalkableGraph {
    cells: Vec<WalkCell>,
    by_xy: FastHashMap<u64, (u32, u32)>,
    stair_count: u64,
    bin_shards: Vec<FastHashMap<u64, (i32, i32, i32, u32, f64)>>,
    min_bin_pts: u32,
}

#[derive(Clone, Copy, Debug)]
struct VoxCell {
    cx: i32,
    cy: i32,
    cz: i32,
    mx: f32,
    my: f32,
    mz: f32,
    count: u32,
    dz: f32,
    on_stair: bool,
}

struct VoxGrid {
    cells: Vec<VoxCell>,
    shards: Vec<FastHashMap<u64, u32>>,
}

impl VoxGrid {
    #[inline(always)]
    fn get(&self, key: u64) -> Option<u32> {
        let s = if self.shards.len() == 1 {
            0
        } else {
            vox_shard(key)
        };
        self.shards[s].get(&key).copied()
    }
}

#[inline(always)]
fn pack_vox3(cx: i32, cy: i32, cz: i32) -> Option<u64> {
    if (cx as i64).abs() >= COORD_LIMIT
        || (cy as i64).abs() >= COORD_LIMIT
        || (cz as i64).abs() >= COORD_LIMIT
    {
        return None;
    }
    let ux = (cx as i64 + COORD_BIAS) as u64;
    let uy = (cy as i64 + COORD_BIAS) as u64;
    let uz = (cz as i64 + COORD_BIAS) as u64;
    Some((ux << 42) | (uy << 21) | uz)
}

#[inline(always)]
fn pack_xy(cx: i32, cy: i32) -> u64 {
    ((cx as u32 as u64) << 32) | (cy as u32 as u64)
}

#[inline(always)]
fn is_finite_pt(p: &[f32; 3]) -> bool {
    p[0].is_finite() & p[1].is_finite() & p[2].is_finite()
}

#[inline(always)]
fn round4(v: f64) -> f64 {
    if v.is_finite() {
        (v * 10_000.0).round() / 10_000.0
    } else {
        0.0
    }
}

fn audit_workers() -> usize {
    std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .clamp(2, 8)
}

fn extract_slab_cells(mut solid: Vec<(i32, i32, i32, f32)>) -> Vec<WalkCell> {
    if solid.is_empty() {
        return Vec::new();
    }
    solid.sort_unstable_by_key(|&(cx, cy, cz, _)| (cx, cy, cz));
    let mut cells: Vec<WalkCell> = Vec::with_capacity(solid.len() / 2 + 16);
    let mut i = 0usize;
    while i < solid.len() {
        let (cx, cy) = (solid[i].0, solid[i].1);
        let mut j = i + 1;
        while j < solid.len() && solid[j].0 == cx && solid[j].1 == cy {
            j += 1;
        }
        let mut prev_floor_z = f32::NEG_INFINITY;
        let mut seg_a = i;
        while seg_a < j {
            let mut seg_b = seg_a + 1;
            while seg_b < j && solid[seg_b].2 - solid[seg_b - 1].2 <= 2 {
                seg_b += 1;
            }
            let z_lo = solid[seg_a].2;
            let z_hi = solid[seg_b - 1].2;
            let slab_h = (z_hi - z_lo + 1) as f32 * WALK_Z_BIN;
            let z_surf = solid[seg_b - 1].3;
            if slab_h <= WALK_MAX_SLAB_H
                && (!prev_floor_z.is_finite() || z_surf - prev_floor_z >= WALK_MIN_LAYER_SEP_M)
            {
                cells.push(WalkCell {
                    cx,
                    cy,
                    z: z_surf,
                    is_stair: false,
                });
                prev_floor_z = z_surf;
            }
            seg_a = seg_b;
        }
        i = j;
    }
    cells
}

fn finalize_cells_with_stairs(
    mut cells: Vec<WalkCell>,
) -> (Vec<WalkCell>, FastHashMap<u64, (u32, u32)>, u64) {
    if cells.is_empty() {
        return (cells, FastHashMap::default(), 0);
    }
    let mut by_xy: FastHashMap<u64, (u32, u32)> = fast_map_with_capacity(cells.len());
    let mut i = 0usize;
    while i < cells.len() {
        let (cx, cy) = (cells[i].cx, cells[i].cy);
        let mut j = i + 1;
        while j < cells.len() && cells[j].cx == cx && cells[j].cy == cy {
            j += 1;
        }
        by_xy.insert(pack_xy(cx, cy), (i as u32, j as u32));
        i = j;
    }

    let n_cells = cells.len();
    let stair_count = if n_cells >= 32_768 {
        let workers = audit_workers();
        let chunk = n_cells.div_ceil(workers);
        let cells_ref = cells.as_slice();
        let by_xy_ref = &by_xy;
        let flags_parts: Vec<(usize, Vec<bool>, u64)> = std::thread::scope(|s| {
            let handles: Vec<_> = (0..n_cells)
                .step_by(chunk)
                .map(|start| {
                    let end = (start + chunk).min(n_cells);
                    s.spawn(move || {
                        let mut flags = vec![false; end - start];
                        let mut cnt = 0u64;
                        for (off, idx) in (start..end).enumerate() {
                            let cx = cells_ref[idx].cx;
                            let cy = cells_ref[idx].cy;
                            let zv = cells_ref[idx].z;
                            let mut has_up = false;
                            let mut has_dn = false;
                            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                                let Some(&(s0, e0)) = by_xy_ref.get(&pack_xy(cx + dx, cy + dy))
                                else {
                                    continue;
                                };
                                for nb in s0 as usize..e0 as usize {
                                    let dz = cells_ref[nb].z - zv;
                                    if (WALK_STAIR_MIN_DZ..=WALK_STAIR_MAX_DZ).contains(&dz) {
                                        has_up = true;
                                    } else if (-WALK_STAIR_MAX_DZ..=-WALK_STAIR_MIN_DZ)
                                        .contains(&dz)
                                    {
                                        has_dn = true;
                                    }
                                }
                                if has_up && has_dn {
                                    break;
                                }
                            }
                            if has_up && has_dn {
                                flags[off] = true;
                                cnt += 1;
                            }
                        }
                        (start, flags, cnt)
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut total = 0u64;
        for (start, flags, cnt) in flags_parts {
            total += cnt;
            for (off, is_s) in flags.into_iter().enumerate() {
                if is_s {
                    cells[start + off].is_stair = true;
                }
            }
        }
        total
    } else {
        let mut cnt = 0u64;
        for idx in 0..n_cells {
            let cx = cells[idx].cx;
            let cy = cells[idx].cy;
            let zv = cells[idx].z;
            let mut has_up = false;
            let mut has_dn = false;
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let Some(&(s0, e0)) = by_xy.get(&pack_xy(cx + dx, cy + dy)) else {
                    continue;
                };
                for nb in s0 as usize..e0 as usize {
                    let dz = cells[nb].z - zv;
                    if (WALK_STAIR_MIN_DZ..=WALK_STAIR_MAX_DZ).contains(&dz) {
                        has_up = true;
                    } else if (-WALK_STAIR_MAX_DZ..=-WALK_STAIR_MIN_DZ).contains(&dz) {
                        has_dn = true;
                    }
                }
                if has_up && has_dn {
                    break;
                }
            }
            if has_up && has_dn {
                cells[idx].is_stair = true;
                cnt += 1;
            }
        }
        cnt
    };
    (cells, by_xy, stair_count)
}

fn build_walkable_graph(points: &[[f32; 3]]) -> WalkableGraph {
    if points.is_empty() {
        return WalkableGraph {
            cells: Vec::new(),
            by_xy: FastHashMap::default(),
            stair_count: 0,
            bin_shards: Vec::new(),
            min_bin_pts: 2,
        };
    }

    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;

    if points.len() >= 65_536 {
        let workers = audit_workers();
        let chunk_len = points.len().div_ceil(workers);
        // Pass 1: parallel L1-cached pre-aggregation into 16 XY-disjoint shards.
        type WalkRec = (u64, i32, i32, i32, u32, f64);
        let worker_parts: Vec<[Vec<WalkRec>; AUDIT_SHARDS]> = std::thread::scope(|s| {
            let handles: Vec<_> = points
                .chunks(chunk_len)
                .map(|chunk| {
                    s.spawn(move || {
                        const CACHE_BITS: usize = 11;
                        const CACHE_LEN: usize = 1 << CACHE_BITS;
                        let mut cache =
                            vec![(u64::MAX, 0i32, 0i32, 0i32, 0u32, 0.0f64); CACHE_LEN];
                        let cap = (chunk.len() / (AUDIT_SHARDS * 6)).max(64);
                        let mut shards: [Vec<WalkRec>; AUDIT_SHARDS] =
                            std::array::from_fn(|_| Vec::with_capacity(cap));
                        for p in chunk {
                            if !is_finite_pt(p) {
                                continue;
                            }
                            let cx = fast_floor_i32(p[0] * inv_xy);
                            let cy = fast_floor_i32(p[1] * inv_xy);
                            let cz = fast_floor_i32(p[2] * inv_z);
                            let Some(key) = pack_vox3(cx, cy, cz) else {
                                continue;
                            };
                            let slot_idx = ((key.wrapping_mul(0x9e37_79b9_7f4a_7c15))
                                >> (64 - CACHE_BITS))
                                as usize;
                            let slot = &mut cache[slot_idx];
                            if slot.0 == key {
                                slot.4 = slot.4.saturating_add(1);
                                slot.5 += p[2] as f64;
                            } else {
                                if slot.0 != u64::MAX {
                                    shards[xy_shard(slot.1, slot.2)].push(*slot);
                                }
                                *slot = (key, cx, cy, cz, 1, p[2] as f64);
                            }
                        }
                        for slot in cache {
                            if slot.0 != u64::MAX {
                                shards[xy_shard(slot.1, slot.2)].push(slot);
                            }
                        }
                        shards
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });

        let mut per_shard: Vec<Vec<Vec<WalkRec>>> = (0..AUDIT_SHARDS)
            .map(|_| Vec::with_capacity(worker_parts.len()))
            .collect();
        for part in worker_parts {
            for (si, v) in part.into_iter().enumerate() {
                per_shard[si].push(v);
            }
        }

        // Pass 2: merge each XY shard in parallel into L2-hot HashMaps and extract slab cells.
        let next_shard = AtomicUsize::new(0);
        let in_slots: Vec<std::sync::Mutex<Option<Vec<Vec<WalkRec>>>>> = per_shard
            .into_iter()
            .map(|v| std::sync::Mutex::new(Some(v)))
            .collect();
        type WalkShardOut = (FastHashMap<u64, (i32, i32, i32, u32, f64)>, Vec<WalkCell>);
        let out_slots: Vec<std::sync::Mutex<Option<WalkShardOut>>> = (0..AUDIT_SHARDS)
            .map(|_| std::sync::Mutex::new(None))
            .collect();
        std::thread::scope(|s| {
            let in_ref = &in_slots;
            let out_ref = &out_slots;
            let next_ref = &next_shard;
            for _ in 0..workers.min(AUDIT_SHARDS) {
                s.spawn(move || loop {
                    let si = next_ref.fetch_add(1, Ordering::Relaxed);
                    if si >= AUDIT_SHARDS {
                        break;
                    }
                    let bufs = in_ref[si].lock().unwrap().take().unwrap();
                    let est: usize = bufs.iter().map(Vec::len).sum::<usize>() / 2 + 64;
                    let mut bins: FastHashMap<u64, (i32, i32, i32, u32, f64)> =
                        fast_map_with_capacity(est);
                    for buf in bufs {
                        for (key, cx, cy, cz, cnt, z_sum) in buf {
                            bins.entry(key)
                                .and_modify(|e| {
                                    e.3 = e.3.saturating_add(cnt);
                                    e.4 += z_sum;
                                })
                                .or_insert((cx, cy, cz, cnt, z_sum));
                        }
                    }
                    let mut solid: Vec<(i32, i32, i32, f32)> =
                        Vec::with_capacity(bins.len() / 2 + 16);
                    for &(cx, cy, cz, cnt, z_sum) in bins.values() {
                        if cnt >= 2 {
                            solid.push((cx, cy, cz, (z_sum / cnt as f64) as f32));
                        }
                    }
                    let shard_cells = extract_slab_cells(solid);
                    *out_ref[si].lock().unwrap() = Some((bins, shard_cells));
                });
            }
        });

        let mut bin_shards = Vec::with_capacity(AUDIT_SHARDS);
        let mut all_cells = Vec::new();
        for slot in out_slots {
            let (bins, scells) = slot.into_inner().unwrap().unwrap();
            bin_shards.push(bins);
            all_cells.extend_from_slice(&scells);
        }
        let mut min_bin_pts = 2u32;
        if all_cells.is_empty() && points.len() >= 16 {
            min_bin_pts = 1;
            let mut solid = Vec::new();
            for shard in &bin_shards {
                for &(cx, cy, cz, cnt, z_sum) in shard.values() {
                    solid.push((cx, cy, cz, (z_sum / cnt as f64) as f32));
                }
            }
            all_cells = extract_slab_cells(solid);
        }
        let (cells, by_xy, stair_count) = finalize_cells_with_stairs(all_cells);
        return WalkableGraph {
            cells,
            by_xy,
            stair_count,
            bin_shards,
            min_bin_pts,
        };
    }

    let est = (points.len() / 6).clamp(64, 1 << 20);
    let mut bins: FastHashMap<u64, (i32, i32, i32, u32, f64)> = fast_map_with_capacity(est);

    for p in points {
        if !is_finite_pt(p) {
            continue;
        }
        let cx = fast_floor_i32(p[0] * inv_xy);
        let cy = fast_floor_i32(p[1] * inv_xy);
        let cz = fast_floor_i32(p[2] * inv_z);
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        bins.entry(key)
            .and_modify(|e| {
                e.3 = e.3.saturating_add(1);
                e.4 += p[2] as f64;
            })
            .or_insert((cx, cy, cz, 1, p[2] as f64));
    }

    let mut min_bin_pts = 2u32;
    let mut solid: Vec<(i32, i32, i32, f32)> = Vec::with_capacity(bins.len() / 2 + 16);
    for &(cx, cy, cz, cnt, z_sum) in bins.values() {
        if cnt >= 2 {
            solid.push((cx, cy, cz, (z_sum / cnt as f64) as f32));
        }
    }
    if solid.is_empty() && points.len() >= 16 {
        min_bin_pts = 1;
        for &(cx, cy, cz, cnt, z_sum) in bins.values() {
            solid.push((cx, cy, cz, (z_sum / cnt as f64) as f32));
        }
    }
    if solid.is_empty() {
        return WalkableGraph {
            cells: Vec::new(),
            by_xy: FastHashMap::default(),
            stair_count: 0,
            bin_shards: vec![bins],
            min_bin_pts,
        };
    }

    let mut g = finalize_walkable_from_solid(solid);
    g.bin_shards = vec![bins];
    g.min_bin_pts = min_bin_pts;
    g
}

fn finalize_walkable_from_solid(solid: Vec<(i32, i32, i32, f32)>) -> WalkableGraph {
    let raw_cells = extract_slab_cells(solid);
    let (cells, by_xy, stair_count) = finalize_cells_with_stairs(raw_cells);
    WalkableGraph {
        cells,
        by_xy,
        stair_count,
        bin_shards: Vec::new(),
        min_bin_pts: 2,
    }
}

/// Rebuilds `WalkableGraph` after removing `remove_mask` by subtracting ONLY
/// the removed points from `walk_before.bin_shards` (avoids re-hashing millions of points).
fn build_walkable_after_removal(
    before: &[[f32; 3]],
    walk_before: &WalkableGraph,
    remove_mask: &[bool],
) -> WalkableGraph {
    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;
    let mut delta: FastHashMap<u64, (u32, f64)> = fast_map_with_capacity(256);
    for (i, &rem) in remove_mask.iter().enumerate() {
        if !rem {
            continue;
        }
        let p = &before[i];
        if !is_finite_pt(p) {
            continue;
        }
        let cx = fast_floor_i32(p[0] * inv_xy);
        let cy = fast_floor_i32(p[1] * inv_xy);
        let cz = fast_floor_i32(p[2] * inv_z);
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        delta
            .entry(key)
            .and_modify(|e| {
                e.0 = e.0.saturating_add(1);
                e.1 += p[2] as f64;
            })
            .or_insert((1, p[2] as f64));
    }

    let min_pts = walk_before.min_bin_pts;
    let total_bins: usize = walk_before.bin_shards.iter().map(FastHashMap::len).sum();
    let mut solid: Vec<(i32, i32, i32, f32)> = Vec::with_capacity(total_bins / 2 + 16);
    for shard in &walk_before.bin_shards {
        for (&key, &(cx, cy, cz, cnt, z_sum)) in shard {
            let (rem_cnt, rem_z) = delta.get(&key).copied().unwrap_or((0, 0.0));
            let new_cnt = cnt.saturating_sub(rem_cnt);
            if new_cnt >= min_pts {
                solid.push((cx, cy, cz, ((z_sum - rem_z) / new_cnt as f64) as f32));
            }
        }
    }
    finalize_walkable_from_solid(solid)
}

impl WalkableGraph {
    #[inline(always)]
    fn bin_get(&self, cx: i32, cy: i32, key: u64) -> Option<(i32, i32, i32, u32, f64)> {
        if self.bin_shards.is_empty() {
            return None;
        }
        let s = if self.bin_shards.len() == 1 {
            0
        } else {
            xy_shard(cx, cy)
        };
        self.bin_shards[s].get(&key).copied()
    }

    #[inline(always)]
    fn floor_below(&self, x: f32, y: f32, z: f32) -> Option<(f32, bool)> {
        let cx = fast_floor_i32(x * (1.0 / WALK_CELL_XY));
        let cy = fast_floor_i32(y * (1.0 / WALK_CELL_XY));
        let &(s, e) = self.by_xy.get(&pack_xy(cx, cy))?;
        let mut best: Option<(f32, bool)> = None;
        for cell in &self.cells[s as usize..e as usize] {
            if cell.z <= z + 0.05 {
                best = Some((cell.z, cell.is_stair));
            }
        }
        best
    }
}

fn build_vox_grid(points: &[[f32; 3]], walk: &WalkableGraph) -> VoxGrid {
    let inv = 1.0 / GHOST_VOX_M;
    if points.len() >= 65_536 {
        let workers = audit_workers();
        let chunk_len = points.len().div_ceil(workers);
        // Pass 1: parallel L1-cached pre-aggregation into 16 voxel shards (eliminating
        // single-threaded 60 MB hash inserts and the 21 MB `pt_vox` array).
        type VoxRec = (u64, i32, i32, i32, f64, f64, f64, u32);
        let worker_parts: Vec<[Vec<VoxRec>; AUDIT_SHARDS]> = std::thread::scope(|s| {
            let handles: Vec<_> = points
                .chunks(chunk_len)
                .map(|chunk| {
                    s.spawn(move || {
                        const CACHE_BITS: usize = 11;
                        const CACHE_LEN: usize = 1 << CACHE_BITS;
                        let mut cache = vec![
                            (u64::MAX, 0i32, 0i32, 0i32, 0.0f64, 0.0f64, 0.0f64, 0u32);
                            CACHE_LEN
                        ];
                        let cap = (chunk.len() / (AUDIT_SHARDS * 5)).max(64);
                        let mut shards: [Vec<VoxRec>; AUDIT_SHARDS] =
                            std::array::from_fn(|_| Vec::with_capacity(cap));
                        for p in chunk {
                            if !is_finite_pt(p) {
                                continue;
                            }
                            let cx = fast_floor_i32(p[0] * inv);
                            let cy = fast_floor_i32(p[1] * inv);
                            let cz = fast_floor_i32(p[2] * inv);
                            let Some(key) = pack_vox3(cx, cy, cz) else {
                                continue;
                            };
                            let slot_idx = ((key.wrapping_mul(0x9e37_79b9_7f4a_7c15))
                                >> (64 - CACHE_BITS))
                                as usize;
                            let slot = &mut cache[slot_idx];
                            if slot.0 == key {
                                slot.4 += p[0] as f64;
                                slot.5 += p[1] as f64;
                                slot.6 += p[2] as f64;
                                slot.7 = slot.7.saturating_add(1);
                            } else {
                                if slot.0 != u64::MAX {
                                    shards[vox_shard(slot.0)].push(*slot);
                                }
                                *slot = (
                                    key,
                                    cx,
                                    cy,
                                    cz,
                                    p[0] as f64,
                                    p[1] as f64,
                                    p[2] as f64,
                                    1,
                                );
                            }
                        }
                        for slot in cache {
                            if slot.0 != u64::MAX {
                                shards[vox_shard(slot.0)].push(slot);
                            }
                        }
                        shards
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });

        let mut per_shard: Vec<Vec<Vec<VoxRec>>> = (0..AUDIT_SHARDS)
            .map(|_| Vec::with_capacity(worker_parts.len()))
            .collect();
        for part in worker_parts {
            for (si, v) in part.into_iter().enumerate() {
                per_shard[si].push(v);
            }
        }

        // Pass 2: merge each voxel shard in parallel + compute means & `floor_below` in parallel.
        let next_shard = AtomicUsize::new(0);
        let in_slots: Vec<std::sync::Mutex<Option<Vec<Vec<VoxRec>>>>> = per_shard
            .into_iter()
            .map(|v| std::sync::Mutex::new(Some(v)))
            .collect();
        let out_slots: Vec<std::sync::Mutex<Option<(FastHashMap<u64, u32>, Vec<VoxCell>)>>> =
            (0..AUDIT_SHARDS)
                .map(|_| std::sync::Mutex::new(None))
                .collect();
        std::thread::scope(|s| {
            let in_ref = &in_slots;
            let out_ref = &out_slots;
            let next_ref = &next_shard;
            for _ in 0..workers.min(AUDIT_SHARDS) {
                s.spawn(move || loop {
                    let si = next_ref.fetch_add(1, Ordering::Relaxed);
                    if si >= AUDIT_SHARDS {
                        break;
                    }
                    let bufs = in_ref[si].lock().unwrap().take().unwrap();
                    let est: usize = bufs.iter().map(Vec::len).sum::<usize>() / 2 + 64;
                    let mut map: FastHashMap<u64, u32> = fast_map_with_capacity(est);
                    let mut cells: Vec<VoxCell> = Vec::with_capacity(est);
                    let mut sums: Vec<[f64; 3]> = Vec::with_capacity(est);
                    for buf in bufs {
                        for (key, cx, cy, cz, sx, sy, sz, cnt) in buf {
                            match map.get(&key) {
                                Some(&id) => {
                                    let i = id as usize;
                                    sums[i][0] += sx;
                                    sums[i][1] += sy;
                                    sums[i][2] += sz;
                                    cells[i].count = cells[i].count.saturating_add(cnt);
                                }
                                None => {
                                    let id = cells.len() as u32;
                                    map.insert(key, id);
                                    sums.push([sx, sy, sz]);
                                    cells.push(VoxCell {
                                        cx,
                                        cy,
                                        cz,
                                        mx: 0.0,
                                        my: 0.0,
                                        mz: 0.0,
                                        count: cnt,
                                        dz: f32::NAN,
                                        on_stair: false,
                                    });
                                }
                            }
                        }
                    }
                    for (c, sum) in cells.iter_mut().zip(sums.iter()) {
                        let inv_n = 1.0 / c.count.max(1) as f64;
                        c.mx = (sum[0] * inv_n) as f32;
                        c.my = (sum[1] * inv_n) as f32;
                        c.mz = (sum[2] * inv_n) as f32;
                        if let Some((fz, on_stair)) = walk.floor_below(c.mx, c.my, c.mz) {
                            c.dz = c.mz - fz;
                            c.on_stair = on_stair;
                        }
                    }
                    *out_ref[si].lock().unwrap() = Some((map, cells));
                });
            }
        });

        let mut shard_maps: Vec<FastHashMap<u64, u32>> = Vec::with_capacity(AUDIT_SHARDS);
        let mut shard_cells_vec: Vec<Vec<VoxCell>> = Vec::with_capacity(AUDIT_SHARDS);
        let mut offsets = [0u32; AUDIT_SHARDS];
        let mut total_cells = 0usize;
        for (si, slot) in out_slots.into_iter().enumerate() {
            let (m, c) = slot.into_inner().unwrap().unwrap();
            offsets[si] = total_cells as u32;
            total_cells += c.len();
            shard_maps.push(m);
            shard_cells_vec.push(c);
        }
        std::thread::scope(|s| {
            for (si, m) in shard_maps.iter_mut().enumerate() {
                let off = offsets[si];
                if off > 0 {
                    s.spawn(move || {
                        for v in m.values_mut() {
                            *v += off;
                        }
                    });
                }
            }
        });
        let mut cells = Vec::with_capacity(total_cells);
        for c in shard_cells_vec {
            cells.extend_from_slice(&c);
        }
        return VoxGrid {
            cells,
            shards: shard_maps,
        };
    }

    let est = (points.len() / 5).clamp(64, 1 << 20);
    let mut map: FastHashMap<u64, u32> = fast_map_with_capacity(est);
    let mut cells: Vec<VoxCell> = Vec::with_capacity(est);
    let mut sums: Vec<[f64; 3]> = Vec::with_capacity(est);

    for p in points {
        if !is_finite_pt(p) {
            continue;
        }
        let cx = fast_floor_i32(p[0] * inv);
        let cy = fast_floor_i32(p[1] * inv);
        let cz = fast_floor_i32(p[2] * inv);
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        match map.get(&key) {
            Some(&id) => {
                let i = id as usize;
                sums[i][0] += p[0] as f64;
                sums[i][1] += p[1] as f64;
                sums[i][2] += p[2] as f64;
                cells[i].count = cells[i].count.saturating_add(1);
            }
            None => {
                let id = cells.len() as u32;
                map.insert(key, id);
                sums.push([p[0] as f64, p[1] as f64, p[2] as f64]);
                cells.push(VoxCell {
                    cx,
                    cy,
                    cz,
                    mx: 0.0,
                    my: 0.0,
                    mz: 0.0,
                    count: 1,
                    dz: f32::NAN,
                    on_stair: false,
                });
            }
        }
    }

    for (c, sum) in cells.iter_mut().zip(sums.iter()) {
        let inv_n = 1.0 / c.count.max(1) as f64;
        c.mx = (sum[0] * inv_n) as f32;
        c.my = (sum[1] * inv_n) as f32;
        c.mz = (sum[2] * inv_n) as f32;
        if let Some((fz, on_stair)) = walk.floor_below(c.mx, c.my, c.mz) {
            c.dz = c.mz - fz;
            c.on_stair = on_stair;
        }
    }

    VoxGrid {
        cells,
        shards: vec![map],
    }
}

/// Detects compact mid-air components suspended 0.25..1.85 m above walkable
/// floor with >= 0.25 m clearance from floor, stairs, walls, and ceilings.
fn detect_detached_ghosts(grid: &VoxGrid) -> (Vec<bool>, u64, u64) {
    let n = grid.cells.len();
    let mut is_cand = vec![false; n];
    let mut cand_ids: Vec<usize> = Vec::new();
    for (i, c) in grid.cells.iter().enumerate() {
        let min_dz = if c.on_stair {
            GHOST_STAIR_MIN_DZ
        } else {
            GHOST_MIN_DZ
        };
        if c.dz.is_finite() && c.dz >= min_dz && c.dz <= GHOST_MAX_DZ {
            is_cand[i] = true;
            cand_ids.push(i);
        }
    }
    if cand_ids.is_empty() {
        return (vec![false; n], 0, 0);
    }

    // Pack candidate voxels into 4x4x4 `u64` bitset blocks (12x smaller than a per-voxel
    // HashMap, L2/L3-resident): checks all 32 neighbors in a handful of bitwise ANDs and skips
    // `vid` lookups completely once a wall/furniture component exceeds `GHOST_MAX_VOXELS`.
    #[derive(Clone, Copy)]
    struct CandBlock {
        bkey: u64,
        occ: u64,
        unvisited: u64,
        base_off: u32,
    }

    let est_blocks = (cand_ids.len() / 8).max(64);
    let mut block_map: FastHashMap<u64, u32> = fast_map_with_capacity(est_blocks);
    let mut blocks: Vec<CandBlock> = Vec::with_capacity(est_blocks);
    let mut cand_blk_info: Vec<(u32, u8, u32)> = Vec::with_capacity(cand_ids.len());
    for &vid in &cand_ids {
        let c = grid.cells[vid];
        let bx = c.cx >> 2;
        let by = c.cy >> 2;
        let bz = c.cz >> 2;
        let Some(bkey) = pack_vox3(bx, by, bz) else {
            continue;
        };
        let lbit = (((c.cz & 3) << 4) | ((c.cy & 3) << 2) | (c.cx & 3)) as u8;
        let bid = match block_map.get(&bkey) {
            Some(&id) => {
                blocks[id as usize].occ |= 1u64 << lbit;
                id
            }
            None => {
                let id = blocks.len() as u32;
                block_map.insert(bkey, id);
                blocks.push(CandBlock {
                    bkey,
                    occ: 1u64 << lbit,
                    unvisited: 0,
                    base_off: 0,
                });
                id
            }
        };
        cand_blk_info.push((bid, lbit, vid as u32));
    }

    let mut total_vids = 0u32;
    for b in &mut blocks {
        b.unvisited = b.occ;
        b.base_off = total_vids;
        total_vids += b.occ.count_ones();
    }
    let mut block_vids = vec![0u32; total_vids as usize];
    for &(bid, lbit, vid) in &cand_blk_info {
        let b = &blocks[bid as usize];
        let rank = (b.occ & ((1u64 << lbit) - 1)).count_ones() as usize;
        block_vids[b.base_off as usize + rank] = vid;
    }

    // Precompute exact 32-neighbor 4x4x4 block bitmasks for every local bit 0..64.
    let mut dir_deltas = [0i64; 27];
    for dz in -1i32..=1 {
        for dy in -1i32..=1 {
            for dx in -1i32..=1 {
                let dir = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                dir_deltas[dir] = offset_delta(dx, dy, dz);
            }
        }
    }
    let mut nb_masks = [[0u64; 27]; 64];
    let mut active_dirs = [0u32; 64];
    for lz in 0i32..4 {
        for ly in 0i32..4 {
            for lx in 0i32..4 {
                let lbit = ((lz << 4) | (ly << 2) | lx) as usize;
                for &(dx, dy, dz) in &BFS_OFFSETS_32 {
                    let nx = lx + dx;
                    let ny = ly + dy;
                    let nz = lz + dz;
                    let dbx = nx >> 2;
                    let dby = ny >> 2;
                    let dbz = nz >> 2;
                    let dir = ((dbz + 1) * 9 + (dby + 1) * 3 + (dbx + 1)) as usize;
                    let nbit = (((nz & 3) << 4) | ((ny & 3) << 2) | (nx & 3)) as u32;
                    nb_masks[lbit][dir] |= 1u64 << nbit;
                    active_dirs[lbit] |= 1u32 << dir;
                }
            }
        }
    }

    let mut comp_nodes: Vec<usize> = Vec::new();
    let mut comp_ranges: Vec<(usize, usize)> = Vec::new();
    let mut comp: Vec<usize> = Vec::with_capacity(GHOST_MAX_VOXELS + 8);
    let mut queue: Vec<(u32, u8)> = Vec::with_capacity(1024);
    const NB_UNKNOWN: u32 = u32::MAX - 1;
    const NB_ABSENT: u32 = u32::MAX;
    let mut cached_bid = u32::MAX;
    let mut cached_nbs = [NB_UNKNOWN; 27];

    for seed_bid in 0..blocks.len() {
        while blocks[seed_bid].unvisited != 0 {
            let seed_bit = blocks[seed_bid].unvisited.trailing_zeros() as u8;
            blocks[seed_bid].unvisited &= !(1u64 << seed_bit);

            comp.clear();
            queue.clear();
            queue.push((seed_bid as u32, seed_bit));
            let sb = blocks[seed_bid];
            let srank = (sb.occ & ((1u64 << seed_bit) - 1)).count_ones() as usize;
            comp.push(block_vids[sb.base_off as usize + srank] as usize);

            let mut head = 0usize;
            let mut too_large = false;
            while head < queue.len() {
                let (u_bid, u_bit) = queue[head];
                head += 1;
                let ub_idx = u_bid as usize;
                let u_lbit = u_bit as usize;

                // Same-block 32-neighbors in a single bitwise AND (zero hash lookup).
                let local_m = nb_masks[u_lbit][13];
                let mut hits = blocks[ub_idx].unvisited & local_m;
                if hits != 0 {
                    blocks[ub_idx].unvisited &= !hits;
                    let occ = blocks[ub_idx].occ;
                    let base = blocks[ub_idx].base_off as usize;
                    while hits != 0 {
                        let b = hits.trailing_zeros() as u8;
                        hits &= hits - 1;
                        queue.push((u_bid, b));
                        if !too_large {
                            if comp.len() < GHOST_MAX_VOXELS {
                                let rank = (occ & ((1u64 << b) - 1)).count_ones() as usize;
                                comp.push(block_vids[base + rank] as usize);
                            } else {
                                too_large = true;
                            }
                        }
                    }
                }

                // Cross-block 32-neighbors with per-block 27-entry L1 neighbor cache:
                // adjacent voxels in the same 4x4x4 block reuse resolved neighbor block IDs.
                if u_bid != cached_bid {
                    cached_bid = u_bid;
                    cached_nbs = [NB_UNKNOWN; 27];
                }
                let bkey = blocks[ub_idx].bkey;
                let mut dirs = active_dirs[u_lbit] & !(1u32 << 13);
                while dirs != 0 {
                    let dir = dirs.trailing_zeros() as usize;
                    dirs &= dirs - 1;
                    let mut nb_bid = cached_nbs[dir];
                    if nb_bid == NB_UNKNOWN {
                        let nb_key = bkey.wrapping_add_signed(dir_deltas[dir]);
                        nb_bid = block_map.get(&nb_key).copied().unwrap_or(NB_ABSENT);
                        cached_nbs[dir] = nb_bid;
                    }
                    if nb_bid == NB_ABSENT {
                        continue;
                    }
                    let nb_idx = nb_bid as usize;
                    let mut nb_hits = blocks[nb_idx].unvisited & nb_masks[u_lbit][dir];
                    if nb_hits != 0 {
                        blocks[nb_idx].unvisited &= !nb_hits;
                        let occ = blocks[nb_idx].occ;
                        let base = blocks[nb_idx].base_off as usize;
                        while nb_hits != 0 {
                            let b = nb_hits.trailing_zeros() as u8;
                            nb_hits &= nb_hits - 1;
                            queue.push((nb_bid, b));
                            if !too_large {
                                if comp.len() < GHOST_MAX_VOXELS {
                                    let rank = (occ & ((1u64 << b) - 1)).count_ones() as usize;
                                    comp.push(block_vids[base + rank] as usize);
                                } else {
                                    too_large = true;
                                }
                            }
                        }
                    }
                }
            }
            if too_large {
                continue;
            }

            let (mut min_x, mut max_x) = (f32::INFINITY, f32::NEG_INFINITY);
            let (mut min_y, mut max_y) = (f32::INFINITY, f32::NEG_INFINITY);
            for &u in &comp {
                let c = grid.cells[u];
                if c.mx < min_x {
                    min_x = c.mx;
                }
                if c.mx > max_x {
                    max_x = c.mx;
                }
                if c.my < min_y {
                    min_y = c.my;
                }
                if c.my > max_y {
                    max_y = c.my;
                }
            }
            if (max_x - min_x).max(max_y - min_y) > GHOST_MAX_XY_SPAN {
                continue;
            }

            let start = comp_nodes.len();
            comp_nodes.extend_from_slice(&comp);
            comp_ranges.push((start, comp_nodes.len()));
        }
    }

    let anchor_deltas: [i64; 80] = std::array::from_fn(|i| {
        let (dx, dy, dz) = if i < 32 {
            BFS_OFFSETS_32[i]
        } else {
            ANCHOR_EXTRA_OFFSETS_48[i - 32]
        };
        offset_delta(dx, dy, dz)
    });
    let safe_lim = (COORD_LIMIT - 3) as i32;
    let clear_sq = GHOST_ANCHOR_CLEAR_M * GHOST_ANCHOR_CLEAR_M;
    let is_unattached = |nodes: &[usize]| -> bool {
        for &u in nodes {
            let c = grid.cells[u];
            if c.cx.abs() < safe_lim && c.cy.abs() < safe_lim && c.cz.abs() < safe_lim {
                let base_key = (((c.cx as i64 + COORD_BIAS) as u64) << 42)
                    | (((c.cy as i64 + COORD_BIAS) as u64) << 21)
                    | ((c.cz as i64 + COORD_BIAS) as u64);
                for &delta in &anchor_deltas {
                    let key = base_key.wrapping_add_signed(delta);
                    let Some(nb_u32) = grid.get(key) else {
                        continue;
                    };
                    let nb = nb_u32 as usize;
                    if is_cand[nb] {
                        continue;
                    }
                    let a = grid.cells[nb];
                    let ex = c.mx - a.mx;
                    let ey = c.my - a.my;
                    let ez = c.mz - a.mz;
                    if ex * ex + ey * ey + ez * ez < clear_sq {
                        return false;
                    }
                }
            } else {
                for &(dx, dy, dz) in BFS_OFFSETS_32.iter().chain(ANCHOR_EXTRA_OFFSETS_48.iter()) {
                    let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                        continue;
                    };
                    let Some(nb_u32) = grid.get(key) else {
                        continue;
                    };
                    let nb = nb_u32 as usize;
                    if is_cand[nb] {
                        continue;
                    }
                    let a = grid.cells[nb];
                    let ex = c.mx - a.mx;
                    let ey = c.my - a.my;
                    let ez = c.mz - a.mz;
                    if ex * ex + ey * ey + ez * ez < clear_sq {
                        return false;
                    }
                }
            }
        }
        true
    };

    let keep_flags: Vec<bool> = if comp_ranges.len() >= 128 {
        let workers = audit_workers();
        let chunk = comp_ranges.len().div_ceil(workers);
        let ranges_ref = comp_ranges.as_slice();
        let nodes_ref = comp_nodes.as_slice();
        let parts: Vec<Vec<bool>> = std::thread::scope(|s| {
            let handles: Vec<_> = ranges_ref
                .chunks(chunk)
                .map(|rc| {
                    s.spawn(move || {
                        rc.iter()
                            .map(|&(a, b)| is_unattached(&nodes_ref[a..b]))
                            .collect::<Vec<bool>>()
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        parts.into_iter().flatten().collect()
    } else {
        comp_ranges
            .iter()
            .map(|&(a, b)| is_unattached(&comp_nodes[a..b]))
            .collect()
    };

    let mut ghost_vox = vec![false; n];
    let mut clusters = 0u64;
    let mut ghost_pts = 0u64;
    for (&(a, b), ok) in comp_ranges.iter().zip(keep_flags) {
        if !ok {
            continue;
        }
        clusters += 1;
        for &u in &comp_nodes[a..b] {
            ghost_vox[u] = true;
            ghost_pts += u64::from(grid.cells[u].count);
        }
    }

    (ghost_vox, clusters, ghost_pts)
}

fn densify_trajectory(trajectory: &[[f32; 3]], step_m: f32) -> Vec<[f32; 3]> {
    let mut out = Vec::with_capacity(trajectory.len().saturating_mul(2));
    let mut prev: Option<[f32; 3]> = None;
    for &p in trajectory {
        if !is_finite_pt(&p) {
            continue;
        }
        if let Some(a) = prev {
            let dx = p[0] - a[0];
            let dy = p[1] - a[1];
            let dz = p[2] - a[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist > step_m && dist <= 2.0 {
                let steps = (dist / step_m).ceil() as usize;
                for s in 1..steps {
                    let t = s as f32 / steps as f32;
                    out.push([a[0] + dx * t, a[1] + dy * t, a[2] + dz * t]);
                }
            }
        }
        out.push(p);
        prev = Some(p);
    }
    out
}

fn estimate_sensor_height(samples: &[[f32; 3]], walk: &WalkableGraph) -> f32 {
    if samples.is_empty() || walk.cells.is_empty() {
        return 0.40;
    }
    let stride = (samples.len() / 160).max(1);
    let mut heights = Vec::with_capacity(160);
    for s in samples.iter().step_by(stride) {
        if let Some((fz, _)) = walk.floor_below(s[0], s[1], s[2]) {
            let h = s[2] - fz;
            if (0.15..=2.20).contains(&h) {
                heights.push(h);
            }
        }
    }
    if heights.len() < 3 {
        return 0.40;
    }
    let mid = heights.len() / 2;
    let (_, med, _) = heights.select_nth_unstable_by(mid, f32::total_cmp);
    med.clamp(0.20, 2.00)
}

/// Detects floating points directly inside the walked trajectory body band,
/// guarding ground, stairs, outer walls, and ceilings.
fn detect_corridor_conflicts(
    grid: &VoxGrid,
    traj_samples: &[[f32; 3]],
    sensor_h: f32,
) -> (Vec<bool>, u64) {
    let n = grid.cells.len();
    if traj_samples.len() < 2 || n == 0 {
        return (vec![false; n], 0);
    }

    const TRAJ_CELL_M: f32 = 0.50;
    let inv_t = 1.0 / TRAJ_CELL_M;
    let mut t_grid: FastHashMap<u64, Vec<usize>> =
        fast_map_with_capacity((traj_samples.len() / 2).max(16));
    for (idx, s) in traj_samples.iter().enumerate() {
        let tx = fast_floor_i32(s[0] * inv_t);
        let ty = fast_floor_i32(s[1] * inv_t);
        t_grid.entry(pack_xy(tx, ty)).or_default().push(idx);
    }

    let r_sq = CORRIDOR_XY_R * CORRIDOR_XY_R;
    let max_pose_above_floor = (sensor_h + 0.80).max(2.10);
    let mut seed_vox = vec![false; n];
    let mut any_seed = false;

    for (i, c) in grid.cells.iter().enumerate() {
        if !c.dz.is_finite() {
            continue;
        }
        let min_dz = if c.on_stair {
            CORRIDOR_STAIR_MIN_DZ
        } else {
            CORRIDOR_MIN_DZ
        };
        if c.dz < min_dz || c.dz > CORRIDOR_MAX_DZ {
            continue;
        }
        let fz = c.mz - c.dz;
        let tx = fast_floor_i32(c.mx * inv_t);
        let ty = fast_floor_i32(c.my * inv_t);
        'pose_search: for dx in -1..=1 {
            for dy in -1..=1 {
                let Some(idxs) = t_grid.get(&pack_xy(tx + dx, ty + dy)) else {
                    continue;
                };
                for &ti in idxs {
                    let s = traj_samples[ti];
                    let ex = c.mx - s[0];
                    let ey = c.my - s[1];
                    if ex * ex + ey * ey > r_sq {
                        continue;
                    }
                    let pose_h = s[2] - fz;
                    if !(0.10..=max_pose_above_floor).contains(&pose_h) {
                        continue;
                    }
                    if c.mz <= s[2] + CORRIDOR_MAX_ABOVE_POSE {
                        seed_vox[i] = true;
                        any_seed = true;
                        break 'pose_search;
                    }
                }
            }
        }
    }
    if !any_seed {
        return (vec![false; n], 0);
    }

    // Group corridor body-band seeds and drop only compact components clear of walls/ceilings.
    let mut visited = vec![false; n];
    let mut conflict_vox = vec![false; n];
    let mut comp = Vec::with_capacity(CORRIDOR_MAX_COMP_VOXELS + 8);
    let mut conflict_pts = 0u64;
    let wall_clear_sq = CORRIDOR_WALL_CLEAR_M * CORRIDOR_WALL_CLEAR_M;

    for seed in 0..n {
        if !seed_vox[seed] || visited[seed] {
            continue;
        }
        comp.clear();
        visited[seed] = true;
        comp.push(seed);
        let mut head = 0usize;
        let mut too_large = false;
        while head < comp.len() {
            let u = comp[head];
            head += 1;
            let c = grid.cells[u];
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                            continue;
                        };
                        let Some(nb_u32) = grid.get(key) else {
                            continue;
                        };
                        let nb = nb_u32 as usize;
                        if seed_vox[nb] && !visited[nb] {
                            visited[nb] = true;
                            comp.push(nb);
                            if comp.len() > CORRIDOR_MAX_COMP_VOXELS {
                                too_large = true;
                            }
                        }
                    }
                }
            }
        }
        if too_large {
            continue;
        }

        let (mut min_x, mut max_x) = (f32::INFINITY, f32::NEG_INFINITY);
        let (mut min_y, mut max_y) = (f32::INFINITY, f32::NEG_INFINITY);
        for &u in &comp {
            let c = grid.cells[u];
            min_x = min_x.min(c.mx);
            max_x = max_x.max(c.mx);
            min_y = min_y.min(c.my);
            max_y = max_y.max(c.my);
        }
        if (max_x - min_x).max(max_y - min_y) > CORRIDOR_MAX_XY_SPAN {
            continue;
        }

        // Reject if touching an outer wall stack (!dz.is_finite()) or ceiling (dz > 1.85).
        let mut touches_static_boundary = false;
        'wall_check: for &u in &comp {
            let c = grid.cells[u];
            for &(dx, dy, dz) in &BFS_OFFSETS_32 {
                let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                    continue;
                };
                let Some(nb_u32) = grid.get(key) else {
                    continue;
                };
                let a = grid.cells[nb_u32 as usize];
                if a.dz.is_finite() && a.dz <= GHOST_MAX_DZ {
                    continue;
                }
                let ex = c.mx - a.mx;
                let ey = c.my - a.my;
                let ez = c.mz - a.mz;
                if ex * ex + ey * ey + ez * ez < wall_clear_sq {
                    touches_static_boundary = true;
                    break 'wall_check;
                }
            }
        }
        if touches_static_boundary {
            continue;
        }

        for &u in &comp {
            conflict_vox[u] = true;
            conflict_pts += u64::from(grid.cells[u].count);
        }
    }

    (conflict_vox, conflict_pts)
}

/// Counts distinct floor blind-spot holes along the walked trajectory lacking
/// floor returns within `0.45 m` (checking both walkable cells and floor-level
/// `0.12 m` voxels so narrow doorways/stairwells with adjacent walls never false-trigger).
fn count_sparse_holes(
    walk: &WalkableGraph,
    grid: Option<&VoxGrid>,
    removed_vox: Option<&[bool]>,
    traj_samples: &[[f32; 3]],
    sensor_h: f32,
) -> u64 {
    if traj_samples.len() < 2 {
        return 0;
    }

    let r_sq = HOLE_RADIUS_M * HOLE_RADIUS_M;
    let max_depth = (sensor_h + 0.85).max(1.50);
    let inv_vox = 1.0 / GHOST_VOX_M;
    let mut missing: Vec<[f32; 3]> = Vec::new();

    for &s in traj_samples {
        let cx0 = fast_floor_i32(s[0] * (1.0 / WALK_CELL_XY));
        let cy0 = fast_floor_i32(s[1] * (1.0 / WALK_CELL_XY));
        let mut has_floor = false;
        'cell_search: for dx in -2..=2 {
            for dy in -2..=2 {
                let Some(&(cs, ce)) = walk.by_xy.get(&pack_xy(cx0 + dx, cy0 + dy)) else {
                    continue;
                };
                let wx = ((cx0 + dx) as f32 + 0.5) * WALK_CELL_XY;
                let wy = ((cy0 + dy) as f32 + 0.5) * WALK_CELL_XY;
                let ex = wx - s[0];
                let ey = wy - s[1];
                if ex * ex + ey * ey > r_sq {
                    continue;
                }
                for cell in &walk.cells[cs as usize..ce as usize] {
                    let below = s[2] - cell.z;
                    if (0.05..=max_depth).contains(&below) {
                        has_floor = true;
                        break 'cell_search;
                    }
                }
            }
        }
        // Fallback check on 0.12 m floor-band voxels in tight doorways/stairwells where
        // an adjacent doorframe/wall shared the 0.25 m cell and suppressed WalkableGraph.
        if !has_floor {
            if let Some(g) = grid {
                let fz_est = s[2] - sensor_h;
                let vx0 = fast_floor_i32(s[0] * inv_vox);
                let vy0 = fast_floor_i32(s[1] * inv_vox);
                let vz_lo = fast_floor_i32((fz_est - 0.35) * inv_vox);
                let vz_hi = fast_floor_i32((fz_est + 0.30).min(s[2] - 0.08) * inv_vox);
                'vox_search: for dx in -3..=3 {
                    for dy in -3..=3 {
                        for vz in vz_lo..=vz_hi {
                            let Some(key) = pack_vox3(vx0 + dx, vy0 + dy, vz) else {
                                continue;
                            };
                            let Some(vid) = g.get(key) else {
                                continue;
                            };
                            if removed_vox.is_some_and(|rv| rv[vid as usize]) {
                                continue;
                            }
                            let c = g.cells[vid as usize];
                            let ex = c.mx - s[0];
                            let ey = c.my - s[1];
                            let below = s[2] - c.mz;
                            if ex * ex + ey * ey <= r_sq && (0.05..=max_depth).contains(&below) {
                                has_floor = true;
                                break 'vox_search;
                            }
                        }
                    }
                }
            }
        }
        if !has_floor {
            missing.push(s);
        }
    }

    if missing.is_empty() {
        return 0;
    }

    // Group nearby missing samples (<= 1.0 m) into distinct hole regions.
    let inv_h = 1.0 / HOLE_MERGE_DIST_M;
    let mut h_grid: FastHashMap<u64, Vec<usize>> = fast_map_with_capacity(missing.len());
    for (idx, p) in missing.iter().enumerate() {
        let gx = (p[0] * inv_h).floor() as i32;
        let gy = (p[1] * inv_h).floor() as i32;
        h_grid.entry(pack_xy(gx, gy)).or_default().push(idx);
    }

    let merge_sq = HOLE_MERGE_DIST_M * HOLE_MERGE_DIST_M;
    let min_cluster_samples = if traj_samples.len() < 8 { 1 } else { 2 };
    let mut visited = vec![false; missing.len()];
    let mut queue = Vec::new();
    let mut hole_count = 0u64;

    for seed in 0..missing.len() {
        if visited[seed] {
            continue;
        }
        visited[seed] = true;
        queue.clear();
        queue.push(seed);
        let mut head = 0usize;
        while head < queue.len() {
            let u = queue[head];
            head += 1;
            let p = missing[u];
            let gx = (p[0] * inv_h).floor() as i32;
            let gy = (p[1] * inv_h).floor() as i32;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let Some(idxs) = h_grid.get(&pack_xy(gx + dx, gy + dy)) else {
                        continue;
                    };
                    for &nb in idxs {
                        if visited[nb] {
                            continue;
                        }
                        let q = missing[nb];
                        let ex = p[0] - q[0];
                        let ey = p[1] - q[1];
                        let ez = p[2] - q[2];
                        if ex * ex + ey * ey + ez * ez <= merge_sq {
                            visited[nb] = true;
                            queue.push(nb);
                        }
                    }
                }
            }
        }
        if queue.len() >= min_cluster_samples {
            hole_count += 1;
        }
    }

    hole_count
}

fn evaluate_gate_with_before(
    before: &[[f32; 3]],
    walk_before: &WalkableGraph,
    grid_removed: Option<(&VoxGrid, &[bool])>,
    remove_mask: &[bool],
) -> (RepairGateResult, Option<WalkableGraph>) {
    let total = before.len();
    let removed_pts = remove_mask.iter().filter(|&&r| r).count() as u64;
    if total == 0 || removed_pts == 0 {
        let gate = RepairGateResult {
            passed: true,
            removed_pts: 0,
            removed_frac: 0.0,
            struct_retention: 1.0,
            walkable_retention: 1.0,
            stair_retention: 1.0,
        };
        return (gate, None);
    }

    let removed_frac = removed_pts as f64 / total as f64;
    let inv_s = 1.0 / STRUCT_VOX_M;
    // Aggregate 0.20 m structural voxels from the already-built 0.12 m VoxGrid (parallel
    // 16-shard reduction on large grids avoids a single-threaded 2M-entry HashMap).
    let (solid_total, solid_kept) = match grid_removed {
        Some((g, rem_vox)) if g.cells.len() >= 32_768 => {
            let workers = audit_workers();
            let chunk = g.cells.len().div_ceil(workers);
            let cells_ref = g.cells.as_slice();
            let worker_parts: Vec<[Vec<(u64, u32, u32)>; AUDIT_SHARDS]> =
                std::thread::scope(|s| {
                    let handles: Vec<_> = (0..cells_ref.len())
                        .step_by(chunk)
                        .map(|start| {
                            let end = (start + chunk).min(cells_ref.len());
                            s.spawn(move || {
                                let cap = ((end - start) / (AUDIT_SHARDS * 2)).max(64);
                                let mut shards: [Vec<(u64, u32, u32)>; AUDIT_SHARDS] =
                                    std::array::from_fn(|_| Vec::with_capacity(cap));
                                for vid in start..end {
                                    let c = cells_ref[vid];
                                    let cx = fast_floor_i32(c.mx * inv_s);
                                    let cy = fast_floor_i32(c.my * inv_s);
                                    let cz = fast_floor_i32(c.mz * inv_s);
                                    if let Some(key) = pack_vox3(cx, cy, cz) {
                                        let kept_inc = if rem_vox[vid] { 0 } else { c.count };
                                        shards[vox_shard(key)].push((key, c.count, kept_inc));
                                    }
                                }
                                shards
                            })
                        })
                        .collect();
                    handles.into_iter().map(|h| h.join().unwrap()).collect()
                });
            let mut per_shard: Vec<Vec<Vec<(u64, u32, u32)>>> = (0..AUDIT_SHARDS)
                .map(|_| Vec::with_capacity(worker_parts.len()))
                .collect();
            for part in worker_parts {
                for (si, v) in part.into_iter().enumerate() {
                    per_shard[si].push(v);
                }
            }
            let next_shard = AtomicUsize::new(0);
            let in_slots: Vec<std::sync::Mutex<Option<Vec<Vec<(u64, u32, u32)>>>>> = per_shard
                .into_iter()
                .map(|v| std::sync::Mutex::new(Some(v)))
                .collect();
            let stats_parts: Vec<(u64, u64, u64, u64)> = std::thread::scope(|s| {
                let in_ref = &in_slots;
                let next_ref = &next_shard;
                let handles: Vec<_> = (0..workers.min(AUDIT_SHARDS))
                    .map(|_| {
                        s.spawn(move || {
                            let (mut st, mut sk, mut at, mut ak) = (0u64, 0u64, 0u64, 0u64);
                            loop {
                                let si = next_ref.fetch_add(1, Ordering::Relaxed);
                                if si >= AUDIT_SHARDS {
                                    break;
                                }
                                let bufs = in_ref[si].lock().unwrap().take().unwrap();
                                let est = bufs.iter().map(Vec::len).sum::<usize>() / 2 + 64;
                                let mut m: FastHashMap<u64, (u32, u32)> =
                                    fast_map_with_capacity(est);
                                for buf in bufs {
                                    for (key, b_inc, k_inc) in buf {
                                        m.entry(key)
                                            .and_modify(|e| {
                                                e.0 = e.0.saturating_add(b_inc);
                                                e.1 = e.1.saturating_add(k_inc);
                                            })
                                            .or_insert((b_inc, k_inc));
                                    }
                                }
                                at += m.len() as u64;
                                for &(bc, kc) in m.values() {
                                    if kc > 0 {
                                        ak += 1;
                                    }
                                    if bc >= 2 {
                                        st += 1;
                                        if kc > 0 {
                                            sk += 1;
                                        }
                                    }
                                }
                            }
                            (st, sk, at, ak)
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            let (mut st, mut sk, mut at, mut ak) = (0u64, 0u64, 0u64, 0u64);
            for (a, b, c, d) in stats_parts {
                st += a;
                sk += b;
                at += c;
                ak += d;
            }
            if st == 0 && at > 0 {
                (at, ak)
            } else {
                (st, sk)
            }
        }
        Some((g, rem_vox)) => {
            let mut m = fast_map_with_capacity((g.cells.len() / 2).clamp(64, 1 << 20));
            for (vid, c) in g.cells.iter().enumerate() {
                let cx = fast_floor_i32(c.mx * inv_s);
                let cy = fast_floor_i32(c.my * inv_s);
                let cz = fast_floor_i32(c.mz * inv_s);
                if let Some(key) = pack_vox3(cx, cy, cz) {
                    let kept_inc = if rem_vox[vid] { 0 } else { c.count };
                    m.entry(key)
                        .and_modify(|e: &mut (u32, u32)| {
                            e.0 = e.0.saturating_add(c.count);
                            e.1 = e.1.saturating_add(kept_inc);
                        })
                        .or_insert((c.count, kept_inc));
                }
            }
            let mut st = 0u64;
            let mut sk = 0u64;
            for &(before_cnt, kept_cnt) in m.values() {
                if before_cnt >= 2 {
                    st += 1;
                    if kept_cnt > 0 {
                        sk += 1;
                    }
                }
            }
            if st == 0 && !m.is_empty() {
                st = m.len() as u64;
                sk = m.values().filter(|&&(_, k)| k > 0).count() as u64;
            }
            (st, sk)
        }
        None => {
            let mut m = fast_map_with_capacity((total / 8).clamp(64, 1 << 20));
            for (i, p) in before.iter().enumerate() {
                if !is_finite_pt(p) {
                    continue;
                }
                let cx = fast_floor_i32(p[0] * inv_s);
                let cy = fast_floor_i32(p[1] * inv_s);
                let cz = fast_floor_i32(p[2] * inv_s);
                if let Some(key) = pack_vox3(cx, cy, cz) {
                    let kept_inc = u32::from(!remove_mask[i]);
                    m.entry(key)
                        .and_modify(|e: &mut (u32, u32)| {
                            e.0 = e.0.saturating_add(1);
                            e.1 = e.1.saturating_add(kept_inc);
                        })
                        .or_insert((1, kept_inc));
                }
            }
            let mut st = 0u64;
            let mut sk = 0u64;
            for &(before_cnt, kept_cnt) in m.values() {
                if before_cnt >= 2 {
                    st += 1;
                    if kept_cnt > 0 {
                        sk += 1;
                    }
                }
            }
            if st == 0 && !m.is_empty() {
                st = m.len() as u64;
                sk = m.values().filter(|&&(_, k)| k > 0).count() as u64;
            }
            (st, sk)
        }
    };
    let struct_retention = if solid_total > 0 {
        solid_kept as f64 / solid_total as f64
    } else {
        1.0
    };

    // Fast path: check whether any removed point even altered a solid walkable bin.
    // Every untouched (cx, cy) column keeps identical walkable cells and stairs.
    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;
    let mut delta: FastHashMap<u64, (i32, i32, u32, f64)> = fast_map_with_capacity(256);
    let mut touched_xy: FastHashSet<u64> = fast_set_with_capacity(256);
    for (i, &rem) in remove_mask.iter().enumerate() {
        if !rem {
            continue;
        }
        let p = &before[i];
        if !is_finite_pt(p) {
            continue;
        }
        let cx = fast_floor_i32(p[0] * inv_xy);
        let cy = fast_floor_i32(p[1] * inv_xy);
        let cz = fast_floor_i32(p[2] * inv_z);
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        touched_xy.insert(pack_xy(cx, cy));
        delta
            .entry(key)
            .and_modify(|e| {
                e.2 = e.2.saturating_add(1);
                e.3 += p[2] as f64;
            })
            .or_insert((cx, cy, 1, p[2] as f64));
    }

    let min_pts = walk_before.min_bin_pts;
    let mut any_walk_bin_changed = false;
    for (&key, &(dcx, dcy, rem_cnt, _)) in &delta {
        if let Some((cx, cy, cz, cnt, _)) = walk_before.bin_get(dcx, dcy, key) {
            let was_solid = cnt >= min_pts;
            let now_solid = cnt.saturating_sub(rem_cnt) >= min_pts;
            if was_solid != now_solid {
                if walk_before.by_xy.contains_key(&pack_xy(cx, cy)) {
                    let _ = cz;
                    any_walk_bin_changed = true;
                    break;
                }
            }
        }
    }

    let (walkable_retention, stair_retention, walk_after_opt) = if !any_walk_bin_changed {
        (1.0, 1.0, None)
    } else if touched_xy.len().saturating_mul(4) < walk_before.by_xy.len() {
        // Recompute ONLY the touched columns instead of sorting the entire map.
        let mut touched_solid: Vec<(i32, i32, i32, f32)> = Vec::new();
        for shard in &walk_before.bin_shards {
            for (&key, &(cx, cy, cz, cnt, z_sum)) in shard {
                if !touched_xy.contains(&pack_xy(cx, cy)) {
                    continue;
                }
                let (rem_cnt, rem_z) = delta
                    .get(&key)
                    .map(|e| (e.2, e.3))
                    .unwrap_or((0, 0.0));
                let new_cnt = cnt.saturating_sub(rem_cnt);
                if new_cnt >= min_pts {
                    touched_solid.push((cx, cy, cz, ((z_sum - rem_z) / new_cnt as f64) as f32));
                }
            }
        }
        let touched_walk = finalize_walkable_from_solid(touched_solid);
        let mut kept_walk = 0u64;
        let mut kept_stairs = 0u64;
        let mut all_touched_matched = true;
        for c in &walk_before.cells {
            let xy = pack_xy(c.cx, c.cy);
            let matched = if !touched_xy.contains(&xy) {
                true
            } else {
                touched_walk.by_xy.get(&xy).is_some_and(|&(s, e)| {
                    touched_walk.cells[s as usize..e as usize]
                        .iter()
                        .any(|ac| (ac.z - c.z).abs() <= WALK_MATCH_Z_TOL)
                })
            };
            if matched {
                kept_walk += 1;
                if c.is_stair {
                    kept_stairs += 1;
                }
            } else {
                all_touched_matched = false;
            }
        }
        let wr = if !walk_before.cells.is_empty() {
            kept_walk as f64 / walk_before.cells.len() as f64
        } else {
            1.0
        };
        let sr = if walk_before.stair_count > 0 {
            kept_stairs as f64 / walk_before.stair_count as f64
        } else {
            1.0
        };
        let full_after = if all_touched_matched {
            None
        } else {
            Some(build_walkable_after_removal(before, walk_before, remove_mask))
        };
        (wr, sr, full_after)
    } else {
        let walk_after = build_walkable_after_removal(before, walk_before, remove_mask);
        let mut kept_walk = 0u64;
        let mut kept_stairs = 0u64;
        for c in &walk_before.cells {
            let matched = walk_after.by_xy.get(&pack_xy(c.cx, c.cy)).is_some_and(|&(s, e)| {
                walk_after.cells[s as usize..e as usize]
                    .iter()
                    .any(|ac| (ac.z - c.z).abs() <= WALK_MATCH_Z_TOL)
            });
            if matched {
                kept_walk += 1;
                if c.is_stair {
                    kept_stairs += 1;
                }
            }
        }
        let wr = if !walk_before.cells.is_empty() {
            kept_walk as f64 / walk_before.cells.len() as f64
        } else {
            1.0
        };
        let sr = if walk_before.stair_count > 0 {
            kept_stairs as f64 / walk_before.stair_count as f64
        } else {
            1.0
        };
        (wr, sr, Some(walk_after))
    };

    let passed = struct_retention >= GATE_MIN_STRUCT_RETENTION
        && walkable_retention >= GATE_MIN_WALKABLE_RETENTION
        && stair_retention >= GATE_MIN_STAIR_RETENTION
        && removed_frac <= GATE_MAX_REMOVED_FRAC;

    let gate = RepairGateResult {
        passed,
        removed_pts,
        removed_frac,
        struct_retention,
        walkable_retention,
        stair_retention,
    };
    (gate, walk_after_opt)
}

/// Evaluates whether applying `remove_mask` to `before` satisfies all blind
/// structural, walkable-floor, stair, and excision-ratio retention gates.
pub fn evaluate_repair_gate(before: &[[f32; 3]], remove_mask: &[bool]) -> RepairGateResult {
    if before.len() != remove_mask.len() {
        return RepairGateResult {
            passed: false,
            removed_pts: 0,
            removed_frac: 0.0,
            struct_retention: 0.0,
            walkable_retention: 0.0,
            stair_retention: 0.0,
        };
    }
    let walk_before = build_walkable_graph(before);
    evaluate_gate_with_before(before, &walk_before, None, remove_mask).0
}

fn build_report(
    point_count: u64,
    walkable_cells: u64,
    stair_cells: u64,
    detached_ghost_clusters: u64,
    detached_ghost_pts: u64,
    corridor_conflict_pts: u64,
    removed_ghost_pts: u64,
    sparse_hole_count: u64,
    struct_retention: f64,
    walkable_retention: f64,
    stair_retention: f64,
    elapsed_ms: u64,
    repaired: bool,
    rolled_back: bool,
) -> MapAuditReport {
    let is_sparse = point_count < SPARSE_MIN_POINTS
        || (point_count < SPARSE_LOW_POINTS && walkable_cells < SPARSE_MIN_WALK_CELLS);

    let mut issues: Vec<String> = Vec::new();
    if rolled_back {
        issues.push(LABEL_GHOSTS_REMAIN.to_owned());
    }
    if sparse_hole_count > 0 {
        issues.push(LABEL_SPARSE_HOLE.to_owned());
    }
    if is_sparse {
        issues.push(LABEL_SPARSE_CLOUD.to_owned());
    }

    let (status, label) = if let Some(primary) = issues.first() {
        (AuditStatus::Warn, primary.clone())
    } else if repaired {
        (AuditStatus::Repaired, LABEL_REPAIRED.to_owned())
    } else {
        (AuditStatus::Pass, LABEL_PASS.to_owned())
    };

    MapAuditReport {
        schema_version: MAP_AUDIT_SCHEMA_VERSION.to_owned(),
        scene_type: SceneType::Indoor.as_str().to_owned(),
        status,
        label,
        issues,
        point_count,
        walkable_cells,
        stair_cells,
        detached_ghost_clusters,
        detached_ghost_pts,
        corridor_conflict_pts,
        removed_ghost_pts,
        sparse_hole_count,
        struct_retention: round4(struct_retention),
        walkable_retention: round4(walkable_retention),
        stair_retention: round4(stair_retention),
        elapsed_ms,
        repaired,
        rolled_back,
    }
}

/// Runs blind quality audit and safe auto-repair with automatic rollback on a
/// saved point cloud and optional walked trajectory.
pub fn audit_and_repair_saved_map(
    points: &mut Vec<[f32; 3]>,
    trajectory: &[[f32; 3]],
) -> MapAuditReport {
    let t0 = Instant::now();
    let walk_before = build_walkable_graph(points);
    let traj_samples = densify_trajectory(trajectory, HOLE_SAMPLE_STEP_M);
    let sensor_h = estimate_sensor_height(&traj_samples, &walk_before);

    let grid = build_vox_grid(points, &walk_before);
    let (ghost_vox, detached_ghost_clusters, detached_ghost_pts) = detect_detached_ghosts(&grid);
    let (corridor_vox, corridor_conflict_pts) =
        detect_corridor_conflicts(&grid, &traj_samples, sensor_h);

    let has_candidates = detached_ghost_pts > 0 || corridor_conflict_pts > 0;
    let mut removed_vox = vec![false; grid.cells.len()];
    let mut remove_mask = vec![false; points.len()];
    let mut candidate_pts = 0u64;
    if has_candidates {
        let mut removed_keys: FastHashSet<u64> = fast_set_with_capacity(
            ((detached_ghost_pts + corridor_conflict_pts) as usize).min(1 << 18),
        );
        for v in 0..grid.cells.len() {
            if ghost_vox[v] || corridor_vox[v] {
                removed_vox[v] = true;
                let c = grid.cells[v];
                if let Some(key) = pack_vox3(c.cx, c.cy, c.cz) {
                    removed_keys.insert(key);
                }
            }
        }
        let inv = 1.0 / GHOST_VOX_M;
        if points.len() >= 65_536 && !removed_keys.is_empty() {
            let workers = audit_workers();
            let chunk = points.len().div_ceil(workers);
            let keys_ref = &removed_keys;
            let pts_ref = points.as_slice();
            let cnts: Vec<u64> = std::thread::scope(|s| {
                let handles: Vec<_> = remove_mask
                    .chunks_mut(chunk)
                    .enumerate()
                    .map(|(ci, m_chunk)| {
                        let start = ci * chunk;
                        let p_chunk = &pts_ref[start..start + m_chunk.len()];
                        s.spawn(move || {
                            let mut c_pts = 0u64;
                            for (dst, p) in m_chunk.iter_mut().zip(p_chunk.iter()) {
                                if !is_finite_pt(p) {
                                    continue;
                                }
                                let cx = fast_floor_i32(p[0] * inv);
                                let cy = fast_floor_i32(p[1] * inv);
                                let cz = fast_floor_i32(p[2] * inv);
                                if let Some(key) = pack_vox3(cx, cy, cz) {
                                    if keys_ref.contains(&key) {
                                        *dst = true;
                                        c_pts += 1;
                                    }
                                }
                            }
                            c_pts
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            });
            candidate_pts = cnts.into_iter().sum();
        } else if !removed_keys.is_empty() {
            for (dst, p) in remove_mask.iter_mut().zip(points.iter()) {
                if !is_finite_pt(p) {
                    continue;
                }
                let cx = fast_floor_i32(p[0] * inv);
                let cy = fast_floor_i32(p[1] * inv);
                let cz = fast_floor_i32(p[2] * inv);
                if let Some(key) = pack_vox3(cx, cy, cz) {
                    if removed_keys.contains(&key) {
                        *dst = true;
                        candidate_pts += 1;
                    }
                }
            }
        }
    }

    if candidate_pts == 0 {
        let sparse_hole_count =
            count_sparse_holes(&walk_before, Some(&grid), None, &traj_samples, sensor_h);
        return build_report(
            points.len() as u64,
            walk_before.cells.len() as u64,
            walk_before.stair_count,
            detached_ghost_clusters,
            detached_ghost_pts,
            corridor_conflict_pts,
            0,
            sparse_hole_count,
            1.0,
            1.0,
            1.0,
            t0.elapsed().as_millis() as u64,
            false,
            false,
        );
    }

    apply_candidate_with_rollback(
        points,
        &walk_before,
        Some((&grid, &removed_vox)),
        &traj_samples,
        sensor_h,
        &remove_mask,
        detached_ghost_clusters,
        detached_ghost_pts,
        corridor_conflict_pts,
        t0,
    )
}

/// Applies an externally provided candidate removal mask through the exact same
/// blind retention gate and rollback guarantee used by `audit_and_repair_saved_map`.
pub fn apply_repair_mask_checked(
    points: &mut Vec<[f32; 3]>,
    trajectory: &[[f32; 3]],
    remove_mask: &[bool],
) -> MapAuditReport {
    let t0 = Instant::now();
    let walk_before = build_walkable_graph(points);
    let traj_samples = densify_trajectory(trajectory, HOLE_SAMPLE_STEP_M);
    let sensor_h = estimate_sensor_height(&traj_samples, &walk_before);
    if remove_mask.len() != points.len() || !remove_mask.iter().any(|&r| r) {
        let sparse_hole_count = count_sparse_holes(&walk_before, None, None, &traj_samples, sensor_h);
        return build_report(
            points.len() as u64,
            walk_before.cells.len() as u64,
            walk_before.stair_count,
            0,
            0,
            0,
            0,
            sparse_hole_count,
            1.0,
            1.0,
            1.0,
            t0.elapsed().as_millis() as u64,
            false,
            false,
        );
    }
    let cand_pts = remove_mask.iter().filter(|&&r| r).count() as u64;
    apply_candidate_with_rollback(
        points,
        &walk_before,
        None,
        &traj_samples,
        sensor_h,
        remove_mask,
        1,
        cand_pts,
        0,
        t0,
    )
}

#[allow(clippy::too_many_arguments)]
fn apply_candidate_with_rollback(
    points: &mut Vec<[f32; 3]>,
    walk_before: &WalkableGraph,
    grid_removed: Option<(&VoxGrid, &[bool])>,
    traj_samples: &[[f32; 3]],
    sensor_h: f32,
    remove_mask: &[bool],
    detached_ghost_clusters: u64,
    detached_ghost_pts: u64,
    corridor_conflict_pts: u64,
    t0: Instant,
) -> MapAuditReport {
    let (gate, walk_after_opt) =
        evaluate_gate_with_before(points, walk_before, grid_removed, remove_mask);
    let grid_ref = grid_removed.map(|(g, _)| g);
    let rem_vox_ref = grid_removed.map(|(_, rv)| rv);
    if !gate.passed {
        // Roll back cleanly: leave `points` completely untouched.
        let sparse_hole_count =
            count_sparse_holes(walk_before, grid_ref, None, traj_samples, sensor_h);
        return build_report(
            points.len() as u64,
            walk_before.cells.len() as u64,
            walk_before.stair_count,
            detached_ghost_clusters,
            detached_ghost_pts,
            corridor_conflict_pts,
            0,
            sparse_hole_count,
            gate.struct_retention,
            gate.walkable_retention,
            gate.stair_retention,
            t0.elapsed().as_millis() as u64,
            false,
            true,
        );
    }

    // Commit verified repair in place.
    let mut write = 0usize;
    for read in 0..points.len() {
        if !remove_mask[read] {
            if write != read {
                points[write] = points[read];
            }
            write += 1;
        }
    }
    points.truncate(write);

    let final_walk = walk_after_opt.as_ref().unwrap_or(walk_before);
    let sparse_hole_count =
        count_sparse_holes(final_walk, grid_ref, rem_vox_ref, traj_samples, sensor_h);
    build_report(
        points.len() as u64,
        final_walk.cells.len() as u64,
        final_walk.stair_count,
        detached_ghost_clusters,
        detached_ghost_pts,
        corridor_conflict_pts,
        gate.removed_pts,
        sparse_hole_count,
        gate.struct_retention,
        gate.walkable_retention,
        gate.stair_retention,
        t0.elapsed().as_millis() as u64,
        true,
        false,
    )
}

/// Convenience wrapper for `SaveMap` pipelines holding `LtMapPointXyz` and `[f64; 3]` poses.
pub fn audit_and_repair_xyz(
    points: &mut Vec<LtMapPointXyz>,
    trajectory: &[[f64; 3]],
) -> MapAuditReport {
    let mut pts_arr: Vec<[f32; 3]> = points.iter().map(|p| [p.x, p.y, p.z]).collect();
    let traj_arr: Vec<[f32; 3]> = trajectory
        .iter()
        .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
        .collect();
    let report = audit_and_repair_saved_map(&mut pts_arr, &traj_arr);
    if report.repaired && !report.rolled_back && pts_arr.len() != points.len() {
        points.clear();
        points.extend(
            pts_arr
                .into_iter()
                .map(|p| LtMapPointXyz { x: p[0], y: p[1], z: p[2] }),
        );
    }
    report
}

pub fn serialize_map_audit_json(report: &MapAuditReport) -> String {
    let mut out = String::with_capacity(512);
    out.push_str("{\n");
    out.push_str("  \"schema_version\": ");
    json_escape_into(&report.schema_version, &mut out);
    out.push_str(",\n  \"scene_type\": ");
    json_escape_into(
        if report.scene_type.is_empty() {
            SceneType::Indoor.as_str()
        } else {
            &report.scene_type
        },
        &mut out,
    );
    out.push_str(",\n  \"status\": ");
    json_escape_into(report.status.as_str(), &mut out);
    out.push_str(",\n  \"label\": ");
    json_escape_into(&report.label, &mut out);
    out.push_str(",\n  \"issues\": [");
    for (i, issue) in report.issues.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        json_escape_into(issue, &mut out);
    }
    out.push_str("],\n  \"repaired\": ");
    out.push_str(if report.repaired { "true" } else { "false" });
    out.push_str(",\n  \"rolled_back\": ");
    out.push_str(if report.rolled_back { "true" } else { "false" });
    out.push_str(&format!(
        ",\n  \"point_count\": {},\n  \"walkable_cells\": {},\n  \"stair_cells\": {},\n  \"detached_ghost_clusters\": {},\n  \"detached_ghost_pts\": {},\n  \"corridor_conflict_pts\": {},\n  \"removed_ghost_pts\": {},\n  \"sparse_hole_count\": {}",
        report.point_count,
        report.walkable_cells,
        report.stair_cells,
        report.detached_ghost_clusters,
        report.detached_ghost_pts,
        report.corridor_conflict_pts,
        report.removed_ghost_pts,
        report.sparse_hole_count,
    ));
    out.push_str(",\n  \"struct_retention\": ");
    format_f64_json(report.struct_retention, &mut out);
    out.push_str(",\n  \"walkable_retention\": ");
    format_f64_json(report.walkable_retention, &mut out);
    out.push_str(",\n  \"stair_retention\": ");
    format_f64_json(report.stair_retention, &mut out);
    out.push_str(&format!(",\n  \"elapsed_ms\": {}\n}}\n", report.elapsed_ms));
    out
}

pub fn parse_map_audit_json(text: &str) -> MapResult<MapAuditReport> {
    let val = parse_json(text)?;
    let obj = val.as_object("map_audit.json")?;
    let schema_version = obj
        .get("schema_version")
        .ok_or_else(|| MapError::invalid_arg("map_audit.json missing schema_version"))?
        .as_str("schema_version")?
        .to_owned();
    if schema_version != MAP_AUDIT_SCHEMA_VERSION {
        return Err(MapError::invalid_arg(format!(
            "unsupported map_audit schema_version '{schema_version}'"
        )));
    }
    let scene_type = match obj.get("scene_type") {
        Some(v) => {
            let raw = v.as_str("scene_type")?;
            SceneType::parse(raw)
                .ok_or_else(|| MapError::invalid_arg(format!("invalid scene_type '{raw}'")))?
                .as_str()
                .to_owned()
        }
        None => SceneType::Indoor.as_str().to_owned(),
    };
    let status_raw = obj
        .get("status")
        .ok_or_else(|| MapError::invalid_arg("map_audit.json missing status"))?
        .as_str("status")?;
    let status = AuditStatus::parse(status_raw)
        .ok_or_else(|| MapError::invalid_arg(format!("invalid audit status '{status_raw}'")))?;
    let label = obj
        .get("label")
        .ok_or_else(|| MapError::invalid_arg("map_audit.json missing label"))?
        .as_str("label")?
        .to_owned();
    let issues_arr = obj
        .get("issues")
        .ok_or_else(|| MapError::invalid_arg("map_audit.json missing issues"))?
        .as_array("issues")?;
    let mut issues = Vec::with_capacity(issues_arr.len());
    for item in issues_arr {
        issues.push(item.as_str("issue")?.to_owned());
    }
    let get_u64 = |k: &str| -> MapResult<u64> {
        obj.get(k)
            .ok_or_else(|| MapError::invalid_arg(format!("map_audit.json missing {k}")))?
            .as_u64(k)
    };
    let get_f64 = |k: &str| -> MapResult<f64> {
        obj.get(k)
            .ok_or_else(|| MapError::invalid_arg(format!("map_audit.json missing {k}")))?
            .as_f64(k)
    };
    let get_bool = |k: &str| -> MapResult<bool> {
        obj.get(k)
            .ok_or_else(|| MapError::invalid_arg(format!("map_audit.json missing {k}")))?
            .as_bool(k)
    };

    Ok(MapAuditReport {
        schema_version,
        scene_type,
        status,
        label,
        issues,
        point_count: get_u64("point_count")?,
        walkable_cells: get_u64("walkable_cells")?,
        stair_cells: get_u64("stair_cells")?,
        detached_ghost_clusters: get_u64("detached_ghost_clusters")?,
        detached_ghost_pts: get_u64("detached_ghost_pts")?,
        corridor_conflict_pts: get_u64("corridor_conflict_pts")?,
        removed_ghost_pts: get_u64("removed_ghost_pts")?,
        sparse_hole_count: get_u64("sparse_hole_count")?,
        struct_retention: get_f64("struct_retention")?,
        walkable_retention: get_f64("walkable_retention")?,
        stair_retention: get_f64("stair_retention")?,
        elapsed_ms: get_u64("elapsed_ms")?,
        repaired: get_bool("repaired")?,
        rolled_back: get_bool("rolled_back")?,
    })
}

/// Atomically writes `map_audit.json` via sibling temp file, fsync, and rename.
pub fn write_map_audit_atomic(path: &Path, report: &MapAuditReport) -> MapResult<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| MapError::io(format!("failed to create dir {}: {e}", parent.display())))?;
        }
    }
    let payload = serialize_map_audit_json(report);
    let seq = TMP_AUDIT_SEQ.fetch_add(1, Ordering::Relaxed);
    let fname = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(MAP_AUDIT_FILENAME);
    let tmp = path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(format!(".{fname}.tmp.{}.{seq}", std::process::id()));
    let write_res = (|| -> std::io::Result<()> {
        let mut f = File::create(&tmp)?;
        f.write_all(payload.as_bytes())?;
        f.flush()?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        return Err(MapError::io(format!(
            "failed to write {}: {err}",
            tmp.display()
        )));
    }
    if let Err(err) = fs::rename(&tmp, path) {
        #[cfg(windows)]
        {
            if path.exists() {
                let _ = fs::remove_file(path);
                if fs::rename(&tmp, path).is_ok() {
                    return Ok(());
                }
            }
        }
        let _ = fs::remove_file(&tmp);
        return Err(MapError::io(format!(
            "failed to promote {} -> {}: {err}",
            tmp.display(),
            path.display()
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_room_with_stairs() -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
        let mut pts = Vec::new();
        // Flat main floor: x in [0.0, 6.0], y in [0.0, 4.0], z = 0.0 (0.10 m spacing).
        for ix in 0..=60 {
            for iy in 0..=40 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0]);
            }
        }
        // Perimeter walls around room: z = 0.0..2.4 m.
        for iz in 0..=24 {
            let z = iz as f32 * 0.10;
            for ix in 0..=60 {
                let x = ix as f32 * 0.10;
                pts.push([x, 0.0, z]);
                pts.push([x, 4.0, z]);
            }
            for iy in 0..=40 {
                let y = iy as f32 * 0.10;
                pts.push([0.0, y, z]);
            }
        }
        // 8-step staircase ascending from x = 6.0 to x = 8.4 (rise 0.15 m, run 0.30 m, width y in [1.0, 3.0]).
        for step in 1..=8 {
            let z = step as f32 * 0.15;
            let x0 = 6.0 + (step - 1) as f32 * 0.30;
            for ix in 0..=3 {
                for iy in 10..=30 {
                    pts.push([x0 + ix as f32 * 0.08, iy as f32 * 0.10, z]);
                }
            }
        }
        // Upper landing: x in [8.4, 10.4], y in [0.5, 3.5], z = 1.20.
        for ix in 0..=20 {
            for iy in 5..=35 {
                pts.push([8.4 + ix as f32 * 0.10, iy as f32 * 0.10, 1.20]);
            }
        }
        // Walked trajectory across floor and up stairs (sensor height 0.40 m).
        let mut traj = Vec::new();
        for i in 0..=20 {
            traj.push([0.8 + i as f32 * 0.25, 2.0, 0.40]);
        }
        for step in 1..=8 {
            traj.push([
                6.0 + (step as f32 - 0.5) * 0.30,
                2.0,
                step as f32 * 0.15 + 0.40,
            ]);
        }
        traj.push([9.0, 2.0, 1.60]);
        (pts, traj)
    }

    // (a) Clean architectural floor + walls + stairs map passes with zero points removed.
    #[test]
    fn clean_map_passes_untouched() {
        let (mut pts, traj) = build_room_with_stairs();
        let orig_len = pts.len();
        let report = audit_and_repair_saved_map(&mut pts, &traj);

        assert_eq!(report.status, AuditStatus::Pass);
        assert_eq!(report.label, LABEL_PASS);
        assert!(report.issues.is_empty(), "issues={:?}", report.issues);
        assert_eq!(report.removed_ghost_pts, 0);
        assert_eq!(report.detached_ghost_clusters, 0);
        assert_eq!(report.corridor_conflict_pts, 0);
        assert_eq!(report.sparse_hole_count, 0);
        assert!(!report.repaired);
        assert!(!report.rolled_back);
        assert_eq!(pts.len(), orig_len);
        assert!(report.walkable_cells > 100);
        assert!(report.stair_cells >= 20, "stair_cells={}", report.stair_cells);
        assert!((report.struct_retention - 1.0).abs() < 1e-6);
        assert!((report.walkable_retention - 1.0).abs() < 1e-6);
        assert!((report.stair_retention - 1.0).abs() < 1e-6);
    }

    // (b) Map with detached mid-air corridor operator ghosts is auto-repaired cleanly
    // while keeping walkable_retention >= 0.98 and stair_retention >= 0.98.
    #[test]
    fn detached_ghosts_repaired_safely() {
        let (mut pts, traj) = build_room_with_stairs();
        let clean_len = pts.len();

        // Inject two detached human-torso ghosts suspended 0.55..1.55 m above floor
        // (one directly in walked corridor, one off to the side in the room).
        let mut injected = 0usize;
        for &(gx, gy) in &[(3.0_f32, 2.0_f32), (2.2_f32, 1.1_f32)] {
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for iz in 0..=8 {
                        pts.push([
                            gx + dx as f32 * 0.08,
                            gy + dy as f32 * 0.08,
                            0.60 + iz as f32 * 0.10,
                        ]);
                        injected += 1;
                    }
                }
            }
        }

        let report = audit_and_repair_saved_map(&mut pts, &traj);
        assert_eq!(report.status, AuditStatus::Repaired, "report={report:?}");
        assert_eq!(report.label, LABEL_REPAIRED);
        assert!(report.issues.is_empty());
        assert!(report.repaired);
        assert!(!report.rolled_back);
        assert_eq!(report.removed_ghost_pts, injected as u64);
        assert_eq!(pts.len(), clean_len);
        assert!(report.walkable_retention >= 0.98);
        assert!(report.stair_retention >= 0.98);
        assert!(report.struct_retention >= GATE_MIN_STRUCT_RETENTION);
    }

    // (c) Map with a large floor blind-spot hole along walked trajectory warns "存在空洞".
    #[test]
    fn floor_hole_triggers_warn() {
        let (mut pts, traj) = build_room_with_stairs();
        // Carve a 1.6 m x 1.6 m floor hole centered on walked trajectory at (3.0, 2.0).
        pts.retain(|p| !(p[2].abs() < 0.05 && (p[0] - 3.0).abs() <= 0.80 && (p[1] - 2.0).abs() <= 0.80));

        let report = audit_and_repair_saved_map(&mut pts, &traj);
        assert_eq!(report.status, AuditStatus::Warn, "report={report:?}");
        assert_eq!(report.label, LABEL_SPARSE_HOLE);
        assert!(report.issues.iter().any(|s| s == LABEL_SPARSE_HOLE));
        assert!(report.sparse_hole_count >= 1);
        assert!(!report.rolled_back);
    }

    // (d) Over-aggressive candidate mask that destroys floor/stairs is rejected and rolled back cleanly.
    #[test]
    fn overclean_candidate_rolls_back() {
        let (mut pts, traj) = build_room_with_stairs();
        let orig = pts.clone();

        // Adversarial candidate tries to strip 25% of floor & stair points.
        let bad_mask: Vec<bool> = pts
            .iter()
            .map(|p| p[0] >= 3.0 && p[0] <= 8.0 && p[2] <= 1.25)
            .collect();

        let gate = evaluate_repair_gate(&pts, &bad_mask);
        assert!(!gate.passed);
        assert!(gate.walkable_retention < GATE_MIN_WALKABLE_RETENTION);

        let report = apply_repair_mask_checked(&mut pts, &traj, &bad_mask);
        assert_eq!(report.status, AuditStatus::Warn);
        assert_eq!(report.label, LABEL_GHOSTS_REMAIN);
        assert!(report.rolled_back);
        assert!(!report.repaired);
        assert_eq!(report.removed_ghost_pts, 0);
        assert_eq!(pts, orig, "rollback must leave original points untouched");
    }

    // Atomic JSON write + parse roundtrip preserves schema and short Chinese labels.
    #[test]
    fn audit_json_roundtrip_atomic() {
        let (mut pts, traj) = build_room_with_stairs();
        let report = audit_and_repair_saved_map(&mut pts, &traj);
        let tmp = std::env::temp_dir().join(format!(
            "lingtu_map_audit_rt_{}_{}.json",
            std::process::id(),
            TMP_AUDIT_SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        write_map_audit_atomic(&tmp, &report).expect("atomic write");
        let raw = fs::read_to_string(&tmp).expect("read audit");
        let parsed = parse_map_audit_json(&raw).expect("parse audit");
        assert_eq!(parsed, report);
        let _ = fs::remove_file(&tmp);
    }

    // Outdoor maps without GNSS/georef warn "缺少定位", while indoor maps stay "建图合格".
    #[test]
    fn outdoor_missing_gnss_warns_indoor_passes() {
        let (mut pts_in, traj) = build_room_with_stairs();
        let mut indoor = audit_and_repair_saved_map(&mut pts_in, &traj);
        indoor.apply_scene_context(SceneType::Indoor, false);
        assert_eq!(indoor.scene_type, "indoor");
        assert_eq!(indoor.status, AuditStatus::Pass);
        assert_eq!(indoor.label, LABEL_PASS);
        assert!(indoor.issues.is_empty());

        let (mut pts_out_no_gnss, traj) = build_room_with_stairs();
        let mut out_no_gnss = audit_and_repair_saved_map(&mut pts_out_no_gnss, &traj);
        out_no_gnss.apply_scene_context(SceneType::Outdoor, false);
        assert_eq!(out_no_gnss.scene_type, "outdoor");
        assert_eq!(out_no_gnss.status, AuditStatus::Warn);
        assert_eq!(out_no_gnss.label, LABEL_MISSING_GNSS);
        assert!(out_no_gnss.issues.iter().any(|s| s == LABEL_MISSING_GNSS));

        let serialized = serialize_map_audit_json(&out_no_gnss);
        let parsed = parse_map_audit_json(&serialized).expect("roundtrip outdoor audit");
        assert_eq!(parsed, out_no_gnss);

        let (mut pts_out_gnss, traj) = build_room_with_stairs();
        let mut out_with_gnss = audit_and_repair_saved_map(&mut pts_out_gnss, &traj);
        out_with_gnss.apply_scene_context(SceneType::Outdoor, true);
        assert_eq!(out_with_gnss.scene_type, "outdoor");
        assert_eq!(out_with_gnss.status, AuditStatus::Pass);
        assert_eq!(out_with_gnss.label, LABEL_PASS);
        assert!(out_with_gnss.issues.is_empty());
    }
}
