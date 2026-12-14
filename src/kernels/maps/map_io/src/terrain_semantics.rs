#![forbid(unsafe_code)]

use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use crate::common::{fast_map_with_capacity, FastHashMap};

pub const TERRAIN_SEMANTICS_FILENAME: &str = "terrain_semantics.bin";
pub const FILE_MAGIC: [u8; 8] = *b"LTTRSEM1";
pub const OBS_MAGIC: [u8; 8] = *b"LTSOBSV1";
pub const RESET_MAGIC: [u8; 8] = *b"LTSRST01";
pub const SNAP_MAGIC: [u8; 8] = *b"LTTRSNP1";
pub const FILE_VERSION: u32 = 1;
pub const DEFAULT_RESOLUTION_M: f32 = 0.15;
pub const DEFAULT_MIN_OBSERVED: u8 = 32;
const MAX_RECORD_COUNT: usize = 2_000_000;
const OBS_HEADER_BYTES: usize = 24;
const OBS_RECORD_BYTES: usize = 16;
const RESET_PACKET_BYTES: usize = 16;
const SNAP_HEADER_BYTES: usize = 32;
const SNAP_RECORD_BYTES: usize = 16;
const FILE_HEADER_BYTES: usize = 24;
const FILE_RECORD_BYTES: usize = 16;

static TMP_FILE_SEQ: AtomicU64 = AtomicU64::new(1);

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TerrainCell {
    pub risk: u8,
    pub steppable: u8,
    pub preferred: u8,
    pub observed: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainSample {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub risk: u8,
    pub steppable: u8,
    pub preferred: u8,
    pub weight: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainCostParams {
    pub risk_weight: f64,
    pub non_pref_weight: f64,
    pub unsteppable_bonus: f64,
    pub min_observed: u8,
    pub support_height_m: f64,
    pub support_z_tol_m: f64,
}

impl Default for TerrainCostParams {
    fn default() -> Self {
        Self {
            risk_weight: 6.0,
            non_pref_weight: 2.0,
            unsteppable_bonus: 12.0,
            min_observed: DEFAULT_MIN_OBSERVED,
            support_height_m: 0.35,
            support_z_tol_m: 0.25,
        }
    }
}

#[inline]
fn floor_cell_coord(coord_m: f64, inv_res: f64) -> Option<i32> {
    if !coord_m.is_finite() {
        return None;
    }
    let scaled = (coord_m * inv_res).floor();
    if scaled < (i32::MIN + 2) as f64 || scaled > (i32::MAX - 2) as f64 {
        return None;
    }
    Some(scaled as i32)
}

#[inline]
fn ema_u8(old: u8, new_val: u8, alpha: f32) -> u8 {
    let updated = (1.0 - alpha) * (old as f32) + alpha * (new_val as f32);
    updated.round().clamp(0.0, 255.0) as u8
}

#[derive(Clone, Debug)]
pub struct TerrainSemanticsGrid {
    resolution_m: f32,
    ema_alpha: f32,
    max_cells: usize,
    generation: u64,
    cells: FastHashMap<(i32, i32, i32), TerrainCell>,
}

impl TerrainSemanticsGrid {
    pub fn new(resolution_m: f32, ema_alpha: f32, max_cells: usize) -> Self {
        let res = if resolution_m.is_finite() && resolution_m > 1e-4 {
            resolution_m
        } else {
            DEFAULT_RESOLUTION_M
        };
        let alpha = if ema_alpha.is_finite() {
            ema_alpha.clamp(0.01, 1.0)
        } else {
            0.35
        };
        Self {
            resolution_m: res,
            ema_alpha: alpha,
            max_cells: max_cells.clamp(1, MAX_RECORD_COUNT),
            generation: 0,
            cells: fast_map_with_capacity(1024),
        }
    }

    pub fn resolution_m(&self) -> f32 {
        self.resolution_m
    }

    pub fn ema_alpha(&self) -> f32 {
        self.ema_alpha
    }

    pub fn generation(&self) -> u64 {
        self.generation
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub fn clear(&mut self) {
        if !self.cells.is_empty() {
            self.cells.clear();
            self.generation = self.generation.saturating_add(1);
        }
    }

    pub fn cell(&self, key: (i32, i32, i32)) -> Option<&TerrainCell> {
        self.cells.get(&key)
    }

    pub fn insert_cell(&mut self, key: (i32, i32, i32), cell: TerrainCell) {
        if cell.observed == 0 {
            return;
        }
        if !self.cells.contains_key(&key) && self.cells.len() >= self.max_cells {
            return;
        }
        self.cells.insert(key, cell);
        self.generation = self.generation.saturating_add(1);
    }

    pub fn ingest_samples(&mut self, samples: &[TerrainSample]) -> usize {
        if samples.is_empty() {
            return 0;
        }
        let inv_res = 1.0 / (self.resolution_m as f64);
        let mut accepted = 0usize;
        for sample in samples {
            let (Some(ix), Some(iy), Some(iz)) = (
                floor_cell_coord(sample.x as f64, inv_res),
                floor_cell_coord(sample.y as f64, inv_res),
                floor_cell_coord(sample.z as f64, inv_res),
            ) else {
                continue;
            };
            let key = (ix, iy, iz);
            if let Some(cell) = self.cells.get_mut(&key) {
                if cell.observed == 0 {
                    cell.risk = sample.risk;
                    cell.steppable = sample.steppable;
                    cell.preferred = sample.preferred;
                    cell.observed = sample.weight.max(64);
                } else {
                    // Asymmetric safety-conservative EMA: escalate newly observed hazards fast,
                    // and decay confirmed hazards slowly so glancing missed frames never erase puddles.
                    let alpha_up = self.ema_alpha.max(0.82);
                    let alpha_down = (self.ema_alpha * 0.18).clamp(0.04, 0.10);
                    let confirmed_hazard =
                        cell.observed >= 96 && (cell.risk >= 200 || cell.steppable <= 55);
                    let alpha_risk = if sample.risk > cell.risk {
                        alpha_up
                    } else if confirmed_hazard {
                        alpha_down
                    } else {
                        self.ema_alpha
                    };
                    let alpha_step = if sample.steppable < cell.steppable {
                        alpha_up
                    } else if confirmed_hazard {
                        alpha_down
                    } else {
                        self.ema_alpha
                    };
                    cell.risk = ema_u8(cell.risk, sample.risk, alpha_risk);
                    cell.steppable = ema_u8(cell.steppable, sample.steppable, alpha_step);
                    cell.preferred = ema_u8(cell.preferred, sample.preferred, self.ema_alpha);
                    cell.observed = cell.observed.saturating_add(sample.weight.max(32));
                }
                accepted += 1;
            } else if self.cells.len() < self.max_cells {
                self.cells.insert(
                    key,
                    TerrainCell {
                        risk: sample.risk,
                        steppable: sample.steppable,
                        preferred: sample.preferred,
                        observed: sample.weight.max(64),
                    },
                );
                accepted += 1;
            }
        }
        if accepted > 0 {
            self.generation = self.generation.saturating_add(1);
        }
        accepted
    }

    pub fn prune_outside_radius(&mut self, center_xyz: [f64; 3], radius_m: f64) -> usize {
        if !center_xyz[0].is_finite() || !center_xyz[1].is_finite() || !radius_m.is_finite() || radius_m <= 0.0 {
            return 0;
        }
        let res = self.resolution_m as f64;
        let r2 = radius_m * radius_m;
        let before = self.cells.len();
        self.cells.retain(|&(ix, iy, _iz), _| {
            let cx = (ix as f64 + 0.5) * res - center_xyz[0];
            let cy = (iy as f64 + 0.5) * res - center_xyz[1];
            cx * cx + cy * cy <= r2
        });
        let removed = before.saturating_sub(self.cells.len());
        if removed > 0 {
            self.generation = self.generation.saturating_add(1);
        }
        removed
    }

    pub fn decay_observed(&mut self, factor: f32, min_keep: u8) -> usize {
        if self.cells.is_empty() || !factor.is_finite() || factor >= 1.0 {
            return 0;
        }
        let f = factor.clamp(0.0, 1.0);
        let keep = min_keep.max(1);
        let before = self.cells.len();
        let mut changed = false;
        self.cells.retain(|_, cell| {
            let scaled = ((cell.observed as f32) * f).floor().clamp(0.0, 255.0) as u8;
            if scaled != cell.observed {
                changed = true;
            }
            if scaled < keep {
                false
            } else {
                cell.observed = scaled;
                true
            }
        });
        let removed = before.saturating_sub(self.cells.len());
        if changed || removed > 0 {
            self.generation = self.generation.saturating_add(1);
        }
        removed
    }

    /// Queries ground-surface semantics at `(x, y)` within `z_ground +/- z_tol_m`.
    pub fn query_ground(
        &self,
        x: f64,
        y: f64,
        z_ground: f64,
        z_tol_m: f64,
        min_obs: u8,
    ) -> Option<TerrainCell> {
        if self.cells.is_empty()
            || !x.is_finite()
            || !y.is_finite()
            || !z_ground.is_finite()
            || !z_tol_m.is_finite()
            || z_tol_m < 0.0
        {
            return None;
        }
        let res = self.resolution_m as f64;
        let inv_res = 1.0 / res;
        let ix = floor_cell_coord(x, inv_res)?;
        let iy = floor_cell_coord(y, inv_res)?;
        let iz_min = floor_cell_coord(z_ground - z_tol_m, inv_res)?;
        let iz_max = floor_cell_coord(z_ground + z_tol_m, inv_res)?;
        let min_obs = min_obs.max(1);

        let mut best: Option<(f64, u8, TerrainCell)> = None;
        for iz in iz_min..=iz_max {
            let Some(&cell) = self.cells.get(&(ix, iy, iz)) else {
                continue;
            };
            if cell.observed < min_obs {
                continue;
            }
            let dz = ((iz as f64 + 0.5) * res - z_ground).abs();
            let replace = match best {
                None => true,
                Some((best_dz, best_obs, _)) => {
                    dz + 1e-9 < best_dz || ((dz - best_dz).abs() <= 1e-9 && cell.observed > best_obs)
                }
            };
            if replace {
                best = Some((dz, cell.observed, cell));
            }
        }
        best.map(|(_, _, cell)| cell)
    }

    pub fn iter_cells(&self) -> impl Iterator<Item = (&(i32, i32, i32), &TerrainCell)> {
        self.cells.iter()
    }
}

#[inline]
pub fn cell_cost_multiplier(cell: TerrainCell, params: &TerrainCostParams) -> f64 {
    let r = (cell.risk as f64) / 255.0;
    let s = (cell.steppable as f64) / 255.0;
    let p = (cell.preferred as f64) / 255.0;
    let u_r = ((r - 0.45) / 0.25).clamp(0.0, 1.0);
    let u_s = ((0.55 - s) / 0.30).clamp(0.0, 1.0);
    let unsteppable = (u_r * u_s) * params.unsteppable_bonus.max(0.0);
    (1.0 + params.risk_weight.max(0.0) * r + params.non_pref_weight.max(0.0) * (1.0 - p) + unsteppable).max(1.0)
}

// Repel local B-splines only from hazardous terrain; penalizing walkable
// non-preferred ground creates a gradient into unobserved voids / drop-offs (0.0).
const LOCAL_HAZARD_COST_FLOOR: f64 = 5.5;

/// Isotropic 9-point footprint spanning robot body radius (`0.48 m` ring + center)
/// so global A*, local A*, and B-spline planners respect wheel-outer puddle/scree rims.
pub const HAZARD_FOOTPRINT_OFFSETS: [[f64; 2]; 9] = [
    [0.0, 0.0],
    [0.48, 0.0],
    [-0.48, 0.0],
    [0.0, 0.48],
    [0.0, -0.48],
    [0.34, 0.34],
    [0.34, -0.34],
    [-0.34, 0.34],
    [-0.34, -0.34],
];

pub const HAZARD_FOOTPRINT_WEIGHTS: [f64; 9] = [0.28, 0.09, 0.09, 0.09, 0.09, 0.09, 0.09, 0.09, 0.09];

#[inline]
pub fn cell_penalty_scalar(cell: TerrainCell, params: &TerrainCostParams) -> f64 {
    (cell_cost_multiplier(cell, params) - LOCAL_HAZARD_COST_FLOOR).max(0.0)
}

#[derive(Clone, Debug, Default)]
pub struct CombinedTerrainSemantics {
    pub static_grid: Option<Arc<TerrainSemanticsGrid>>,
    pub live_grid: Option<Arc<TerrainSemanticsGrid>>,
}

impl CombinedTerrainSemantics {
    pub fn is_empty(&self) -> bool {
        self.static_len() == 0 && self.live_len() == 0
    }

    pub fn static_len(&self) -> usize {
        self.static_grid.as_ref().map_or(0, |g| g.len())
    }

    pub fn live_len(&self) -> usize {
        self.live_grid.as_ref().map_or(0, |g| g.len())
    }

    pub fn resolution_m(&self) -> f32 {
        self.live_grid
            .as_ref()
            .or(self.static_grid.as_ref())
            .map_or(DEFAULT_RESOLUTION_M, |g| g.resolution_m())
    }

    pub fn query_ground(
        &self,
        x: f64,
        y: f64,
        z_ground: f64,
        z_tol_m: f64,
        min_obs: u8,
    ) -> Option<TerrainCell> {
        if let Some(ref live) = self.live_grid {
            if let Some(cell) = live.query_ground(x, y, z_ground, z_tol_m, min_obs) {
                return Some(cell);
            }
        }
        self.static_grid
            .as_ref()
            .and_then(|s| s.query_ground(x, y, z_ground, z_tol_m, min_obs))
    }

    pub fn cost_multiplier_at_surface(&self, xyz: [f64; 3], params: &TerrainCostParams) -> f64 {
        self.query_ground(xyz[0], xyz[1], xyz[2], params.support_z_tol_m, params.min_observed)
            .map_or(1.0, |cell| cell_cost_multiplier(cell, params))
    }

    pub fn cost_multiplier_at_body(&self, body_xyz: [f64; 3], params: &TerrainCostParams) -> f64 {
        let z_ground = body_xyz[2] - params.support_height_m;
        self.query_ground(
            body_xyz[0],
            body_xyz[1],
            z_ground,
            params.support_z_tol_m,
            params.min_observed,
        )
        .map_or(1.0, |cell| cell_cost_multiplier(cell, params))
    }

    /// Evaluates ground-surface semantic multiplier across the `0.48 m` isotropic ring
    /// ONLY elevating outer samples when unsteppable/high-hazard (`>= LOCAL_HAZARD_COST_FLOOR`).
    pub fn hazard_footprint_cost_at_surface(&self, xyz: [f64; 3], params: &TerrainCostParams) -> f64 {
        let mut worst = self.cost_multiplier_at_surface(xyz, params);
        for &[ox, oy] in &HAZARD_FOOTPRINT_OFFSETS[1..] {
            let c = self.cost_multiplier_at_surface([xyz[0] + ox, xyz[1] + oy, xyz[2]], params);
            if c >= LOCAL_HAZARD_COST_FLOOR && c > worst {
                worst = c;
            }
        }
        worst
    }

    pub fn hazard_footprint_cost_at_body(&self, body_xyz: [f64; 3], params: &TerrainCostParams) -> f64 {
        let z_ground = body_xyz[2] - params.support_height_m;
        self.hazard_footprint_cost_at_surface([body_xyz[0], body_xyz[1], z_ground], params)
    }

    /// C1-continuous 3x3 uniform quadratic B-spline penalty and exact analytical XY gradient.
    pub fn bspline_penalty_and_grad(
        &self,
        body_xyz: [f64; 3],
        params: &TerrainCostParams,
    ) -> (f64, [f64; 2]) {
        if self.is_empty()
            || !body_xyz[0].is_finite()
            || !body_xyz[1].is_finite()
            || !body_xyz[2].is_finite()
        {
            return (0.0, [0.0, 0.0]);
        }
        let res = (self.resolution_m() as f64).max(1e-3);
        let z_ground = body_xyz[2] - params.support_height_m;
        let ux = body_xyz[0] / res - 0.5;
        let uy = body_xyz[1] / res - 0.5;
        let kx_f = ux.round();
        let ky_f = uy.round();
        if !kx_f.is_finite()
            || !ky_f.is_finite()
            || kx_f < (i32::MIN + 2) as f64
            || kx_f > (i32::MAX - 2) as f64
            || ky_f < (i32::MIN + 2) as f64
            || ky_f > (i32::MAX - 2) as f64
        {
            return (0.0, [0.0, 0.0]);
        }
        let kx = kx_f as i32;
        let ky = ky_f as i32;
        let dx = ux - kx_f;
        let dy = uy - ky_f;

        let wx = [
            0.5 * (0.5 - dx) * (0.5 - dx),
            0.75 - dx * dx,
            0.5 * (0.5 + dx) * (0.5 + dx),
        ];
        let dwx = [(dx - 0.5) / res, (-2.0 * dx) / res, (dx + 0.5) / res];
        let wy = [
            0.5 * (0.5 - dy) * (0.5 - dy),
            0.75 - dy * dy,
            0.5 * (0.5 + dy) * (0.5 + dy),
        ];
        let dwy = [(dy - 0.5) / res, (-2.0 * dy) / res, (dy + 0.5) / res];

        let mut penalty = 0.0_f64;
        let mut grad_x = 0.0_f64;
        let mut grad_y = 0.0_f64;
        for (ax, ox) in (-1..=1).enumerate() {
            let cx = ((kx + ox) as f64 + 0.5) * res;
            for (ay, oy) in (-1..=1).enumerate() {
                let cy = ((ky + oy) as f64 + 0.5) * res;
                let p = self
                    .query_ground(
                        cx,
                        cy,
                        z_ground,
                        params.support_z_tol_m,
                        params.min_observed,
                    )
                    .map_or(0.0, |c| cell_penalty_scalar(c, params));
                if p == 0.0 {
                    continue;
                }
                penalty += wx[ax] * wy[ay] * p;
                grad_x += dwx[ax] * wy[ay] * p;
                grad_y += wx[ax] * dwy[ay] * p;
            }
        }
        (penalty, [grad_x, grad_y])
    }
}

pub fn encode_reset(stamp_ns: i64) -> Vec<u8> {
    let mut out = Vec::with_capacity(RESET_PACKET_BYTES);
    out.extend_from_slice(&RESET_MAGIC);
    out.extend_from_slice(&stamp_ns.to_le_bytes());
    out
}

pub fn decode_reset(bytes: &[u8]) -> Option<i64> {
    if bytes.len() != RESET_PACKET_BYTES || bytes[..8] != RESET_MAGIC {
        return None;
    }
    Some(i64::from_le_bytes(bytes[8..16].try_into().ok()?))
}

pub fn encode_observation(samples: &[TerrainSample], stamp_ns: i64, voxel_size_m: f32) -> Vec<u8> {
    let count = samples.len().min(MAX_RECORD_COUNT);
    let mut out = Vec::with_capacity(OBS_HEADER_BYTES + count * OBS_RECORD_BYTES);
    out.extend_from_slice(&OBS_MAGIC);
    out.extend_from_slice(&stamp_ns.to_le_bytes());
    out.extend_from_slice(&voxel_size_m.to_le_bytes());
    out.extend_from_slice(&(count as u32).to_le_bytes());
    for s in &samples[..count] {
        out.extend_from_slice(&s.x.to_le_bytes());
        out.extend_from_slice(&s.y.to_le_bytes());
        out.extend_from_slice(&s.z.to_le_bytes());
        out.push(s.risk);
        out.push(s.steppable);
        out.push(s.preferred);
        out.push(s.weight);
    }
    out
}

pub fn decode_observation(bytes: &[u8]) -> Result<(i64, f32, Vec<TerrainSample>), String> {
    if bytes.len() < OBS_HEADER_BYTES {
        return Err("terrain observation payload truncated".to_owned());
    }
    if bytes[..8] != OBS_MAGIC {
        return Err("invalid terrain observation magic".to_owned());
    }
    let stamp_ns = i64::from_le_bytes(bytes[8..16].try_into().unwrap());
    let voxel_size_m = f32::from_le_bytes(bytes[16..20].try_into().unwrap());
    if !voxel_size_m.is_finite() || voxel_size_m <= 1e-4 {
        return Err(format!("invalid terrain observation voxel size: {voxel_size_m}"));
    }
    let count = u32::from_le_bytes(bytes[20..24].try_into().unwrap()) as usize;
    if count > MAX_RECORD_COUNT {
        return Err(format!("terrain observation count exceeds limit: {count}"));
    }
    let expected_len = OBS_HEADER_BYTES
        .checked_add(count.checked_mul(OBS_RECORD_BYTES).ok_or("observation byte overflow")?)
        .ok_or("observation header overflow")?;
    if bytes.len() != expected_len {
        return Err(format!(
            "terrain observation length mismatch: expected {expected_len}, got {}",
            bytes.len()
        ));
    }

    let mut samples = Vec::with_capacity(count);
    let mut off = OBS_HEADER_BYTES;
    for _ in 0..count {
        let rec = &bytes[off..off + OBS_RECORD_BYTES];
        samples.push(TerrainSample {
            x: f32::from_le_bytes(rec[0..4].try_into().unwrap()),
            y: f32::from_le_bytes(rec[4..8].try_into().unwrap()),
            z: f32::from_le_bytes(rec[8..12].try_into().unwrap()),
            risk: rec[12],
            steppable: rec[13],
            preferred: rec[14],
            weight: rec[15],
        });
        off += OBS_RECORD_BYTES;
    }
    Ok((stamp_ns, voxel_size_m, samples))
}

fn collect_sorted_cells(grid: &TerrainSemanticsGrid) -> Vec<((i32, i32, i32), TerrainCell)> {
    let mut entries: Vec<((i32, i32, i32), TerrainCell)> = grid
        .cells
        .iter()
        .filter(|(_, c)| c.observed > 0)
        .map(|(&k, &v)| (k, v))
        .collect();
    entries.sort_unstable_by_key(|(k, _)| *k);
    if entries.len() > MAX_RECORD_COUNT {
        entries.truncate(MAX_RECORD_COUNT);
    }
    entries
}

fn encode_cell_records(out: &mut Vec<u8>, entries: &[((i32, i32, i32), TerrainCell)]) {
    for &((ix, iy, iz), cell) in entries {
        out.extend_from_slice(&ix.to_le_bytes());
        out.extend_from_slice(&iy.to_le_bytes());
        out.extend_from_slice(&iz.to_le_bytes());
        out.push(cell.risk);
        out.push(cell.steppable);
        out.push(cell.preferred);
        out.push(cell.observed);
    }
}

fn decode_cell_records(
    body: &[u8],
    count: usize,
    resolution_m: f32,
) -> Result<TerrainSemanticsGrid, String> {
    let mut grid = TerrainSemanticsGrid::new(resolution_m, 0.35, MAX_RECORD_COUNT);
    let mut off = 0usize;
    for _ in 0..count {
        let rec = &body[off..off + FILE_RECORD_BYTES];
        let ix = i32::from_le_bytes(rec[0..4].try_into().unwrap());
        let iy = i32::from_le_bytes(rec[4..8].try_into().unwrap());
        let iz = i32::from_le_bytes(rec[8..12].try_into().unwrap());
        let cell = TerrainCell {
            risk: rec[12],
            steppable: rec[13],
            preferred: rec[14],
            observed: rec[15],
        };
        if cell.observed > 0 {
            grid.cells.insert((ix, iy, iz), cell);
        }
        off += FILE_RECORD_BYTES;
    }
    Ok(grid)
}

pub fn encode_snapshot(grid: &TerrainSemanticsGrid, generation: u64, stamp_ns: i64) -> Vec<u8> {
    let entries = collect_sorted_cells(grid);
    let count = entries.len();
    let mut out = Vec::with_capacity(SNAP_HEADER_BYTES + count * SNAP_RECORD_BYTES);
    out.extend_from_slice(&SNAP_MAGIC);
    out.extend_from_slice(&generation.to_le_bytes());
    out.extend_from_slice(&stamp_ns.to_le_bytes());
    out.extend_from_slice(&grid.resolution_m.to_le_bytes());
    out.extend_from_slice(&(count as u32).to_le_bytes());
    encode_cell_records(&mut out, &entries);
    out
}

pub fn decode_snapshot(bytes: &[u8]) -> Result<(u64, i64, TerrainSemanticsGrid), String> {
    if bytes.len() < SNAP_HEADER_BYTES {
        return Err("terrain snapshot payload truncated".to_owned());
    }
    if bytes[..8] != SNAP_MAGIC {
        return Err("invalid terrain snapshot magic".to_owned());
    }
    let generation = u64::from_le_bytes(bytes[8..16].try_into().unwrap());
    let stamp_ns = i64::from_le_bytes(bytes[16..24].try_into().unwrap());
    let resolution_m = f32::from_le_bytes(bytes[24..28].try_into().unwrap());
    if !resolution_m.is_finite() || resolution_m <= 1e-4 {
        return Err(format!("invalid terrain snapshot resolution: {resolution_m}"));
    }
    let count = u32::from_le_bytes(bytes[28..32].try_into().unwrap()) as usize;
    if count > MAX_RECORD_COUNT {
        return Err(format!("terrain snapshot count exceeds limit: {count}"));
    }
    let expected_len = SNAP_HEADER_BYTES
        .checked_add(count.checked_mul(SNAP_RECORD_BYTES).ok_or("snapshot byte overflow")?)
        .ok_or("snapshot header overflow")?;
    if bytes.len() != expected_len {
        return Err(format!(
            "terrain snapshot length mismatch: expected {expected_len}, got {}",
            bytes.len()
        ));
    }
    let mut grid = decode_cell_records(&bytes[SNAP_HEADER_BYTES..], count, resolution_m)?;
    grid.generation = generation;
    Ok((generation, stamp_ns, grid))
}

pub fn write_terrain_semantics_atomic(path: &Path, grid: &TerrainSemanticsGrid) -> Result<(), String> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent)
        .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;

    let entries = collect_sorted_cells(grid);
    let count = entries.len();
    let mut buf = Vec::with_capacity(FILE_HEADER_BYTES + count * FILE_RECORD_BYTES);
    buf.extend_from_slice(&FILE_MAGIC);
    buf.extend_from_slice(&FILE_VERSION.to_le_bytes());
    buf.extend_from_slice(&grid.resolution_m.to_le_bytes());
    buf.extend_from_slice(&(count as u32).to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    encode_cell_records(&mut buf, &entries);

    let seq = TMP_FILE_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_name = format!(
        ".{}.tmp.{}.{}",
        TERRAIN_SEMANTICS_FILENAME,
        std::process::id(),
        seq
    );
    let tmp_path = parent.join(tmp_name);
    {
        let mut f = File::create(&tmp_path)
            .map_err(|e| format!("failed to create {}: {e}", tmp_path.display()))?;
        f.write_all(&buf)
            .and_then(|_| f.sync_all())
            .map_err(|e| {
                let _ = fs::remove_file(&tmp_path);
                format!("failed to write {}: {e}", tmp_path.display())
            })?;
    }
    fs::rename(&tmp_path, path).map_err(|e| {
        let _ = fs::remove_file(&tmp_path);
        format!("failed to rename {} -> {}: {e}", tmp_path.display(), path.display())
    })
}

pub fn read_terrain_semantics(path: &Path) -> Result<TerrainSemanticsGrid, String> {
    let bytes =
        fs::read(path).map_err(|e| format!("failed to read {}: {e}", path.display()))?;
    if bytes.len() < FILE_HEADER_BYTES {
        return Err(format!("{} is truncated", path.display()));
    }
    if bytes[..8] != FILE_MAGIC {
        return Err(format!("{} has invalid magic", path.display()));
    }
    let version = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    if version != FILE_VERSION {
        return Err(format!("unsupported terrain semantics version: {version}"));
    }
    let resolution_m = f32::from_le_bytes(bytes[12..16].try_into().unwrap());
    if !resolution_m.is_finite() || resolution_m <= 1e-4 {
        return Err(format!("invalid terrain file resolution: {resolution_m}"));
    }
    let count = u32::from_le_bytes(bytes[16..20].try_into().unwrap()) as usize;
    if count > MAX_RECORD_COUNT {
        return Err(format!("terrain file count exceeds limit: {count}"));
    }
    let expected_len = FILE_HEADER_BYTES
        .checked_add(count.checked_mul(FILE_RECORD_BYTES).ok_or("file byte overflow")?)
        .ok_or("file header overflow")?;
    if bytes.len() != expected_len {
        return Err(format!(
            "{} length mismatch: expected {expected_len}, got {}",
            path.display(),
            bytes.len()
        ));
    }
    decode_cell_records(&bytes[FILE_HEADER_BYTES..], count, resolution_m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn ema_and_observed_accumulation() {
        let mut grid = TerrainSemanticsGrid::new(0.15, 0.5, 10_000);
        grid.ingest_samples(&[TerrainSample {
            x: 1.10,
            y: 2.05,
            z: 0.05,
            risk: 200,
            steppable: 20,
            preferred: 0,
            weight: 40,
        }]);
        let key = (7, 13, 0);
        let c1 = *grid.cell(key).unwrap();
        assert_eq!(c1.risk, 200);
        assert_eq!(c1.observed, 64);

        grid.ingest_samples(&[TerrainSample {
            x: 1.12,
            y: 2.08,
            z: 0.08,
            risk: 100,
            steppable: 120,
            preferred: 100,
            weight: 50,
        }]);
        let c2 = *grid.cell(key).unwrap();
        assert_eq!(c2.risk, 150);
        assert_eq!(c2.steppable, 70);
        assert_eq!(c2.preferred, 50);
        assert_eq!(c2.observed, 114);
    }

    #[test]
    fn ground_query_respects_floor_separation() {
        let mut grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        grid.ingest_samples(&[
            TerrainSample {
                x: 2.0,
                y: 1.0,
                z: 0.02,
                risk: 255,
                steppable: 0,
                preferred: 0,
                weight: 100,
            },
            TerrainSample {
                x: 2.0,
                y: 1.0,
                z: 3.02,
                risk: 0,
                steppable: 255,
                preferred: 255,
                weight: 100,
            },
        ]);

        let params = TerrainCostParams::default();
        let combined = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(grid)),
            live_grid: None,
        };
        let mult_floor0 = combined.cost_multiplier_at_body([2.0, 1.0, 0.35], &params);
        let mult_floor3 = combined.cost_multiplier_at_body([2.0, 1.0, 3.35], &params);
        assert!(mult_floor0 > 10.0, "expected high cost at z=0, got {mult_floor0}");
        assert!((mult_floor3 - 1.0).abs() < 1e-6, "expected safe cost at z=3, got {mult_floor3}");
    }

    #[test]
    fn live_overrides_static_and_radius_prunes() {
        let mut s_grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        s_grid.ingest_samples(&[TerrainSample {
            x: 1.0,
            y: 1.0,
            z: 0.0,
            risk: 250,
            steppable: 0,
            preferred: 0,
            weight: 100,
        }]);
        let mut l_grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        l_grid.ingest_samples(&[
            TerrainSample {
                x: 1.0,
                y: 1.0,
                z: 0.0,
                risk: 0,
                steppable: 255,
                preferred: 255,
                weight: 100,
            },
            TerrainSample {
                x: 25.0,
                y: 0.0,
                z: 0.0,
                risk: 255,
                steppable: 0,
                preferred: 0,
                weight: 100,
            },
        ]);
        let pruned = l_grid.prune_outside_radius([0.0, 0.0, 0.0], 12.0);
        assert_eq!(pruned, 1);
        assert_eq!(l_grid.len(), 1);

        let combined = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(s_grid)),
            live_grid: Some(Arc::new(l_grid)),
        };
        let cell = combined.query_ground(1.0, 1.0, 0.0, 0.25, 32).unwrap();
        assert_eq!(cell.risk, 0);
        assert_eq!(cell.preferred, 255);
    }

    #[test]
    fn wire_and_file_round_trips_validate() {
        let samples = vec![
            TerrainSample {
                x: 0.5,
                y: -0.5,
                z: 0.0,
                risk: 255,
                steppable: 0,
                preferred: 0,
                weight: 120,
            },
            TerrainSample {
                x: 1.2,
                y: 0.3,
                z: 0.05,
                risk: 0,
                steppable: 255,
                preferred: 255,
                weight: 90,
            },
        ];
        let obs_bytes = encode_observation(&samples, 123_456, 0.15);
        let (ts, res, decoded_samples) = decode_observation(&obs_bytes).unwrap();
        assert_eq!(ts, 123_456);
        assert!((res - 0.15).abs() < 1e-6);
        assert_eq!(decoded_samples, samples);

        let mut grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        assert_eq!(grid.ingest_samples(&decoded_samples), 2);
        let snap_bytes = encode_snapshot(&grid, 7, 999);
        let (gen, sts, snap_grid) = decode_snapshot(&snap_bytes).unwrap();
        assert_eq!(gen, 7);
        assert_eq!(sts, 999);
        assert_eq!(snap_grid.len(), 2);

        let uniq = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos();
        let dir = std::env::temp_dir().join(format!("lt_tsem_{}_{uniq}", std::process::id()));
        let fpath = dir.join(TERRAIN_SEMANTICS_FILENAME);
        write_terrain_semantics_atomic(&fpath, &grid).unwrap();
        let loaded = read_terrain_semantics(&fpath).unwrap();
        assert_eq!(loaded.len(), 2);
        let q = loaded.query_ground(0.5, -0.5, 0.0, 0.25, 32).unwrap();
        assert_eq!(q.risk, 255);
        let _ = fs::remove_dir_all(&dir);

        assert!(decode_observation(b"BAD").is_err());
        assert!(decode_snapshot(b"BAD").is_err());
    }

    #[test]
    fn bilinear_gradient_pushes_away_from_puddle() {
        let mut grid = TerrainSemanticsGrid::new(0.15, 0.5, 10_000);
        // Puddle around x in [1.0, 2.0], y >= 0.0
        for xi in 0..8 {
            for yi in 0..8 {
                grid.ingest_samples(&[TerrainSample {
                    x: 1.0 + xi as f32 * 0.15,
                    y: yi as f32 * 0.15,
                    z: 0.0,
                    risk: 255,
                    steppable: 0,
                    preferred: 0,
                    weight: 100,
                }]);
            }
        }
        let combined = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(grid)),
            live_grid: None,
        };
        let params = TerrainCostParams::default();
        // Probe near y = 0.0 edge: penalty increases as y -> +inf, so dy > 0
        // (L-BFGS descent moves in -grad, away from positive y puddle).
        let (pen, grad) = combined.bspline_penalty_and_grad([1.4, -0.02, 0.35], &params);
        assert!(pen > 0.0, "expected edge penalty > 0, got {pen}");
        assert!(grad[1] > 1.0, "expected positive gy gradient toward puddle, got {:?}", grad);

        // Verify analytical gradient matches finite differences across cell edges and corners.
        let eps = 1e-5;
        for &[px, py] in &[
            [1.4, -0.02],
            [1.0001, 0.0749],
            [1.12, 0.1499],
            [1.52, 0.22],
        ] {
            let (_p0, g) = combined.bspline_penalty_and_grad([px, py, 0.35], &params);
            let fx_hi = combined.bspline_penalty_and_grad([px + eps, py, 0.35], &params).0;
            let fx_lo = combined.bspline_penalty_and_grad([px - eps, py, 0.35], &params).0;
            let fy_hi = combined.bspline_penalty_and_grad([px, py + eps, 0.35], &params).0;
            let fy_lo = combined.bspline_penalty_and_grad([px, py - eps, 0.35], &params).0;
            let fd_x = (fx_hi - fx_lo) / (2.0 * eps);
            let fd_y = (fy_hi - fy_lo) / (2.0 * eps);
            assert!(
                (g[0] - fd_x).abs() < 1e-3 && (g[1] - fd_y).abs() < 1e-3,
                "gradient mismatch at ({px}, {py}): analytical={g:?}, fd=[{fd_x}, {fd_y}]"
            );
        }
    }

    #[test]
    fn walkable_grass_has_zero_bspline_penalty() {
        let mut grid = TerrainSemanticsGrid::new(0.15, 0.5, 10_000);
        for xi in 0..6 {
            for yi in 0..6 {
                grid.ingest_samples(&[TerrainSample {
                    x: 1.0 + xi as f32 * 0.15,
                    y: yi as f32 * 0.15,
                    z: 0.0,
                    risk: 64,
                    steppable: 255,
                    preferred: 0,
                    weight: 100,
                }]);
            }
        }
        let params = TerrainCostParams::default();
        let grass_only = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(grid)),
            live_grid: None,
        };
        let (pen, grad) = grass_only.bspline_penalty_and_grad([1.4, -0.02, 0.35], &params);
        assert_eq!(pen, 0.0, "walkable grass must not repel into unobserved voids");
        assert_eq!(grad, [0.0, 0.0], "walkable grass gradient must be zero");

        let mut haz_grid = TerrainSemanticsGrid::new(0.15, 0.5, 10_000);
        for xi in 0..6 {
            for yi in 0..6 {
                haz_grid.ingest_samples(&[TerrainSample {
                    x: 1.0 + xi as f32 * 0.15,
                    y: yi as f32 * 0.15,
                    z: 0.0,
                    risk: 255,
                    steppable: 0,
                    preferred: 0,
                    weight: 100,
                }]);
            }
        }
        let hazard = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(haz_grid)),
            live_grid: None,
        };
        let (h_pen, h_grad) = hazard.bspline_penalty_and_grad([1.4, -0.02, 0.35], &params);
        assert!(h_pen > 0.0, "hazard edge must retain positive penalty: {h_pen}");
        assert!(h_grad[1] > 1.0, "hazard edge must retain repulsion gradient: {h_grad:?}");
    }

    #[test]
    fn asymmetric_ema_preserves_puddle_across_glancing_miss() {
        let mut grid = TerrainSemanticsGrid::new(0.15, 0.35, 10_000);
        grid.ingest_samples(&[TerrainSample {
            x: 1.0,
            y: 1.0,
            z: 0.0,
            risk: 255,
            steppable: 0,
            preferred: 0,
            weight: 100,
        }]);
        for _ in 0..2 {
            grid.ingest_samples(&[TerrainSample {
                x: 1.0,
                y: 1.0,
                z: 0.0,
                risk: 10,
                steppable: 255,
                preferred: 255,
                weight: 100,
            }]);
        }
        let cell = grid
            .query_ground(1.0, 1.0, 0.0, 0.25, 32)
            .expect("confirmed puddle cell");
        let mult = cell_cost_multiplier(cell, &TerrainCostParams::default());
        assert!(
            mult > 15.0,
            "puddle cost must survive 2 missed frames: mult={mult}, cell={cell:?}"
        );
    }

    #[test]
    fn hazard_footprint_inflates_puddle_not_grass() {
        let params = TerrainCostParams::default();
        let mut grass_grid = TerrainSemanticsGrid::new(0.25, 0.35, 10_000);
        grass_grid.ingest_samples(&[TerrainSample {
            x: 1.45,
            y: 0.0,
            z: 0.0,
            risk: 60,
            steppable: 255,
            preferred: 0,
            weight: 100,
        }]);
        let grass_sem = CombinedTerrainSemantics {
            static_grid: Some(Arc::new(grass_grid)),
            live_grid: None,
        };
        let grass_cost = grass_sem.hazard_footprint_cost_at_surface([1.0, 0.0, 0.0], &params);
        assert!(
            (grass_cost - 1.0).abs() < 1e-6,
            "adjacent walkable grass must not inflate center cost: {grass_cost}"
        );

        let mut puddle_grid = TerrainSemanticsGrid::new(0.25, 0.35, 10_000);
        puddle_grid.ingest_samples(&[TerrainSample {
            x: 1.45,
            y: 0.0,
            z: 0.0,
            risk: 255,
            steppable: 0,
            preferred: 0,
            weight: 100,
        }]);
        let puddle_sem = CombinedTerrainSemantics {
            static_grid: None,
            live_grid: Some(Arc::new(puddle_grid)),
        };
        let puddle_cost = puddle_sem.hazard_footprint_cost_at_surface([1.0, 0.0, 0.0], &params);
        assert!(
            puddle_cost > 18.0,
            "adjacent unsteppable puddle at 0.45 m must inflate center cost > 18: {puddle_cost}"
        );
    }

    #[test]
    fn reset_packet_and_temporal_decay_work() {
        let pkt = encode_reset(42_000);
        assert_eq!(decode_reset(&pkt), Some(42_000));
        assert_eq!(decode_reset(b"SHORT"), None);
        assert_eq!(decode_reset(&encode_observation(&[], 1, 0.15)), None);

        let mut grid = TerrainSemanticsGrid::new(0.15, 0.5, 100);
        grid.ingest_samples(&[TerrainSample {
            x: 0.5,
            y: 0.5,
            z: 0.0,
            risk: 200,
            steppable: 100,
            preferred: 0,
            weight: 80,
        }]);
        let gen0 = grid.generation();
        assert_eq!(grid.decay_observed(0.5, 20), 0);
        assert!(grid.generation() > gen0);
        let c = grid.query_ground(0.5, 0.5, 0.0, 0.2, 1).unwrap();
        assert_eq!(c.observed, 40);
        let removed = grid.decay_observed(0.25, 20);
        assert_eq!(removed, 1);
        assert!(grid.is_empty());
    }
}
