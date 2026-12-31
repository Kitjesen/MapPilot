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
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use lingtu_map_io::common::{
    fast_map_with_capacity, fast_set_with_capacity, format_f64_json, json_escape_into, parse_json,
    FastHashMap, FastHashSet, LtMapPointXyz, MapError, MapResult,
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

struct WalkableGraph {
    cells: Vec<WalkCell>,
    by_xy: FastHashMap<u64, (u32, u32)>,
    stair_count: u64,
    bins: FastHashMap<u64, (i32, i32, i32, u32, f32)>,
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
    map: FastHashMap<u64, u32>,
    pt_vox: Vec<u32>,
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
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}

#[inline(always)]
fn round4(v: f64) -> f64 {
    if v.is_finite() {
        (v * 10_000.0).round() / 10_000.0
    } else {
        0.0
    }
}

fn build_walkable_graph(points: &[[f32; 3]]) -> WalkableGraph {
    if points.is_empty() {
        return WalkableGraph {
            cells: Vec::new(),
            by_xy: FastHashMap::default(),
            stair_count: 0,
            bins: FastHashMap::default(),
            min_bin_pts: 2,
        };
    }

    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;
    let est = (points.len() / 6).clamp(64, 1 << 20);
    let mut bins: FastHashMap<u64, (i32, i32, i32, u32, f32)> = fast_map_with_capacity(est);

    for p in points {
        if !is_finite_pt(p) {
            continue;
        }
        let cx = (p[0] * inv_xy).floor() as i32;
        let cy = (p[1] * inv_xy).floor() as i32;
        let cz = (p[2] * inv_z).floor() as i32;
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        bins.entry(key)
            .and_modify(|e| {
                e.3 = e.3.saturating_add(1);
                e.4 += p[2];
            })
            .or_insert((cx, cy, cz, 1, p[2]));
    }

    let mut min_bin_pts = 2u32;
    let mut solid: Vec<(i32, i32, i32, f32)> = Vec::with_capacity(bins.len() / 2 + 16);
    for &(cx, cy, cz, cnt, z_sum) in bins.values() {
        if cnt >= 2 {
            solid.push((cx, cy, cz, z_sum / cnt as f32));
        }
    }
    if solid.is_empty() && points.len() >= 16 {
        min_bin_pts = 1;
        for &(cx, cy, cz, cnt, z_sum) in bins.values() {
            solid.push((cx, cy, cz, z_sum / cnt as f32));
        }
    }
    if solid.is_empty() {
        return WalkableGraph {
            cells: Vec::new(),
            by_xy: FastHashMap::default(),
            stair_count: 0,
            bins,
            min_bin_pts,
        };
    }

    let mut g = finalize_walkable_from_solid(solid);
    g.bins = bins;
    g.min_bin_pts = min_bin_pts;
    g
}

fn finalize_walkable_from_solid(mut solid: Vec<(i32, i32, i32, f32)>) -> WalkableGraph {
    if solid.is_empty() {
        return WalkableGraph {
            cells: Vec::new(),
            by_xy: FastHashMap::default(),
            stair_count: 0,
            bins: FastHashMap::default(),
            min_bin_pts: 2,
        };
    }
    solid.sort_unstable_by_key(|&(cx, cy, cz, _)| (cx, cy, cz));

    let mut cells: Vec<WalkCell> = Vec::with_capacity(solid.len() / 2 + 16);
    let mut by_xy: FastHashMap<u64, (u32, u32)> = fast_map_with_capacity(solid.len() / 2 + 16);

    let mut i = 0usize;
    while i < solid.len() {
        let (cx, cy) = (solid[i].0, solid[i].1);
        let mut j = i + 1;
        while j < solid.len() && solid[j].0 == cx && solid[j].1 == cy {
            j += 1;
        }
        let col_start = cells.len() as u32;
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
        let col_end = cells.len() as u32;
        if col_end > col_start {
            by_xy.insert(pack_xy(cx, cy), (col_start, col_end));
        }
        i = j;
    }

    let mut stair_count = 0u64;
    let n_cells = cells.len();
    for idx in 0..n_cells {
        let cx = cells[idx].cx;
        let cy = cells[idx].cy;
        let zv = cells[idx].z;
        let mut has_up = false;
        let mut has_dn = false;
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let Some(&(s, e)) = by_xy.get(&pack_xy(cx + dx, cy + dy)) else {
                continue;
            };
            for nb in s as usize..e as usize {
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
            stair_count += 1;
        }
    }

    WalkableGraph {
        cells,
        by_xy,
        stair_count,
        bins: FastHashMap::default(),
        min_bin_pts: 2,
    }
}

/// Rebuilds `WalkableGraph` after removing `remove_mask` by subtracting ONLY
/// the removed points from `walk_before.bins` (avoids re-hashing millions of points).
fn build_walkable_after_removal(
    before: &[[f32; 3]],
    walk_before: &WalkableGraph,
    remove_mask: &[bool],
) -> WalkableGraph {
    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;
    let mut delta: FastHashMap<u64, (u32, f32)> = fast_map_with_capacity(256);
    for (i, &rem) in remove_mask.iter().enumerate() {
        if !rem {
            continue;
        }
        let p = &before[i];
        if !is_finite_pt(p) {
            continue;
        }
        let cx = (p[0] * inv_xy).floor() as i32;
        let cy = (p[1] * inv_xy).floor() as i32;
        let cz = (p[2] * inv_z).floor() as i32;
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        delta
            .entry(key)
            .and_modify(|e| {
                e.0 = e.0.saturating_add(1);
                e.1 += p[2];
            })
            .or_insert((1, p[2]));
    }

    let min_pts = walk_before.min_bin_pts;
    let mut solid: Vec<(i32, i32, i32, f32)> = Vec::with_capacity(walk_before.bins.len() / 2 + 16);
    for (&key, &(cx, cy, cz, cnt, z_sum)) in &walk_before.bins {
        let (rem_cnt, rem_z) = delta.get(&key).copied().unwrap_or((0, 0.0));
        let new_cnt = cnt.saturating_sub(rem_cnt);
        if new_cnt >= min_pts {
            solid.push((cx, cy, cz, (z_sum - rem_z) / new_cnt as f32));
        }
    }
    finalize_walkable_from_solid(solid)
}

impl WalkableGraph {
    #[inline]
    fn floor_below(&self, x: f32, y: f32, z: f32) -> Option<(f32, bool)> {
        let cx = (x / WALK_CELL_XY).floor() as i32;
        let cy = (y / WALK_CELL_XY).floor() as i32;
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
    let est = (points.len() / 5).clamp(64, 1 << 20);
    let mut map: FastHashMap<u64, u32> = fast_map_with_capacity(est);
    let mut cells: Vec<VoxCell> = Vec::with_capacity(est);
    let mut pt_vox = vec![u32::MAX; points.len()];

    for (i, p) in points.iter().enumerate() {
        if !is_finite_pt(p) {
            continue;
        }
        let cx = (p[0] * inv).floor() as i32;
        let cy = (p[1] * inv).floor() as i32;
        let cz = (p[2] * inv).floor() as i32;
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        let vid = match map.get(&key) {
            Some(&id) => {
                let c = &mut cells[id as usize];
                c.mx += p[0];
                c.my += p[1];
                c.mz += p[2];
                c.count = c.count.saturating_add(1);
                id
            }
            None => {
                let id = cells.len() as u32;
                map.insert(key, id);
                cells.push(VoxCell {
                    cx,
                    cy,
                    cz,
                    mx: p[0],
                    my: p[1],
                    mz: p[2],
                    count: 1,
                    dz: f32::NAN,
                    on_stair: false,
                });
                id
            }
        };
        pt_vox[i] = vid;
    }

    for c in &mut cells {
        let inv_n = 1.0 / c.count.max(1) as f32;
        c.mx *= inv_n;
        c.my *= inv_n;
        c.mz *= inv_n;
        if let Some((fz, on_stair)) = walk.floor_below(c.mx, c.my, c.mz) {
            c.dz = c.mz - fz;
            c.on_stair = on_stair;
        }
    }

    VoxGrid { cells, map, pt_vox }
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

    // Cache-compact lookup map containing only candidate voxels.
    let mut cand_map: FastHashMap<u64, u32> = fast_map_with_capacity(cand_ids.len());
    for &vid in &cand_ids {
        let c = grid.cells[vid];
        if let Some(key) = pack_vox3(c.cx, c.cy, c.cz) {
            cand_map.insert(key, vid as u32);
        }
    }

    let mut visited = vec![false; n];
    let mut ghost_vox = vec![false; n];
    let mut comp: Vec<usize> = Vec::with_capacity(GHOST_MAX_VOXELS + 8);
    let mut clusters = 0u64;
    let mut ghost_pts = 0u64;
    let clear_sq = GHOST_ANCHOR_CLEAR_M * GHOST_ANCHOR_CLEAR_M;

    for &seed in &cand_ids {
        if visited[seed] {
            continue;
        }
        comp.clear();
        visited[seed] = true;
        comp.push(seed);
        let mut head = 0usize;
        let mut too_large = false;

        // 32-neighbor BFS (dx^2 + dy^2 + dz^2 <= 4 at 0.12 m -> <= 0.24 m spacing).
        while head < comp.len() {
            let u = comp[head];
            head += 1;
            let c = grid.cells[u];
            for &(dx, dy, dz) in &BFS_OFFSETS_32 {
                let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                    continue;
                };
                let Some(&nb_u32) = cand_map.get(&key) else {
                    continue;
                };
                let nb = nb_u32 as usize;
                if !visited[nb] {
                    visited[nb] = true;
                    comp.push(nb);
                    if comp.len() > GHOST_MAX_VOXELS {
                        too_large = true;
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
        if (max_x - min_x).max(max_y - min_y) > GHOST_MAX_XY_SPAN {
            continue;
        }

        // Check nearest anchor offsets first (d2 <= 4, then 5..=6) for immediate early exit.
        let mut attached = false;
        'anchor_check: for &u in &comp {
            let c = grid.cells[u];
            for &(dx, dy, dz) in BFS_OFFSETS_32.iter().chain(ANCHOR_EXTRA_OFFSETS_48.iter()) {
                let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                    continue;
                };
                let Some(&nb_u32) = grid.map.get(&key) else {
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
                    attached = true;
                    break 'anchor_check;
                }
            }
        }
        if attached {
            continue;
        }

        clusters += 1;
        for &u in &comp {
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
        let tx = (s[0] * inv_t).floor() as i32;
        let ty = (s[1] * inv_t).floor() as i32;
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
        let tx = (c.mx * inv_t).floor() as i32;
        let ty = (c.my * inv_t).floor() as i32;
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
                        let Some(&nb_u32) = grid.map.get(&key) else {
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
                let Some(&nb_u32) = grid.map.get(&key) else {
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
        let cx0 = (s[0] / WALK_CELL_XY).floor() as i32;
        let cy0 = (s[1] / WALK_CELL_XY).floor() as i32;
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
                let vx0 = (s[0] * inv_vox).floor() as i32;
                let vy0 = (s[1] * inv_vox).floor() as i32;
                let vz_lo = ((fz_est - 0.35) * inv_vox).floor() as i32;
                let vz_hi = ((fz_est + 0.30).min(s[2] - 0.08) * inv_vox).floor() as i32;
                'vox_search: for dx in -3..=3 {
                    for dy in -3..=3 {
                        for vz in vz_lo..=vz_hi {
                            let Some(key) = pack_vox3(vx0 + dx, vy0 + dy, vz) else {
                                continue;
                            };
                            let Some(&vid) = g.map.get(&key) else {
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
    // Aggregate 0.20 m structural voxels from the already-built 0.12 m VoxGrid when
    // removal is voxel-aligned (10-20x fewer hash inserts on multi-million point clouds).
    let mut vox_counts: FastHashMap<u64, (u32, u32)> = match grid_removed {
        Some((g, rem_vox)) => {
            let mut m = fast_map_with_capacity((g.cells.len() / 2).clamp(64, 1 << 20));
            for (vid, c) in g.cells.iter().enumerate() {
                let cx = (c.mx * inv_s).floor() as i32;
                let cy = (c.my * inv_s).floor() as i32;
                let cz = (c.mz * inv_s).floor() as i32;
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
            m
        }
        None => {
            let mut m = fast_map_with_capacity((total / 8).clamp(64, 1 << 20));
            for (i, p) in before.iter().enumerate() {
                if !is_finite_pt(p) {
                    continue;
                }
                let cx = (p[0] * inv_s).floor() as i32;
                let cy = (p[1] * inv_s).floor() as i32;
                let cz = (p[2] * inv_s).floor() as i32;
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
            m
        }
    };

    let mut solid_total = 0u64;
    let mut solid_kept = 0u64;
    for &(before_cnt, kept_cnt) in vox_counts.values() {
        if before_cnt >= 2 {
            solid_total += 1;
            if kept_cnt > 0 {
                solid_kept += 1;
            }
        }
    }
    if solid_total == 0 && !vox_counts.is_empty() {
        solid_total = vox_counts.len() as u64;
        solid_kept = vox_counts.values().filter(|&&(_, k)| k > 0).count() as u64;
    }
    vox_counts.clear();
    let struct_retention = if solid_total > 0 {
        solid_kept as f64 / solid_total as f64
    } else {
        1.0
    };

    // Fast path: check whether any removed point even altered a solid walkable bin.
    // Every untouched (cx, cy) column keeps identical walkable cells and stairs.
    let inv_xy = 1.0 / WALK_CELL_XY;
    let inv_z = 1.0 / WALK_Z_BIN;
    let mut delta: FastHashMap<u64, (u32, f32)> = fast_map_with_capacity(256);
    let mut touched_xy: FastHashSet<u64> = fast_set_with_capacity(256);
    for (i, &rem) in remove_mask.iter().enumerate() {
        if !rem {
            continue;
        }
        let p = &before[i];
        if !is_finite_pt(p) {
            continue;
        }
        let cx = (p[0] * inv_xy).floor() as i32;
        let cy = (p[1] * inv_xy).floor() as i32;
        let cz = (p[2] * inv_z).floor() as i32;
        let Some(key) = pack_vox3(cx, cy, cz) else {
            continue;
        };
        touched_xy.insert(pack_xy(cx, cy));
        delta
            .entry(key)
            .and_modify(|e| {
                e.0 = e.0.saturating_add(1);
                e.1 += p[2];
            })
            .or_insert((1, p[2]));
    }

    let min_pts = walk_before.min_bin_pts;
    let mut any_walk_bin_changed = false;
    for (&key, &(rem_cnt, _)) in &delta {
        if let Some(&(cx, cy, cz, cnt, _)) = walk_before.bins.get(&key) {
            let was_solid = cnt >= min_pts;
            let now_solid = cnt.saturating_sub(rem_cnt) >= min_pts;
            if was_solid != now_solid {
                // Only affects walkable columns if this (cx, cy) has or is near walkable cells.
                if walk_before.by_xy.contains_key(&pack_xy(cx, cy)) {
                    // Check whether this bin's z is within any walkable layer's slab (<= 0.75 m)
                    // or could alter slab merging.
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
        for (&key, &(cx, cy, cz, cnt, z_sum)) in &walk_before.bins {
            if !touched_xy.contains(&pack_xy(cx, cy)) {
                continue;
            }
            let (rem_cnt, rem_z) = delta.get(&key).copied().unwrap_or((0, 0.0));
            let new_cnt = cnt.saturating_sub(rem_cnt);
            if new_cnt >= min_pts {
                touched_solid.push((cx, cy, cz, (z_sum - rem_z) / new_cnt as f32));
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
        for v in 0..grid.cells.len() {
            if ghost_vox[v] || corridor_vox[v] {
                removed_vox[v] = true;
            }
        }
        for (i, &vid) in grid.pt_vox.iter().enumerate() {
            if vid != u32::MAX && removed_vox[vid as usize] {
                remove_mask[i] = true;
                candidate_pts += 1;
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
