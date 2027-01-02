#![forbid(unsafe_code)]

//! Save-time removal of dynamic returns inside the mapping robot's swept body
//! corridor (`pose_corridor`).
//!
//! DUFOMap raycasting only marks voxels `seen_free` outside `min_range` with
//! `inflate_unknown` erosion, so an operator following behind the robot along a
//! one-way corridor or stairwell can survive when no later scan casts rays
//! behind them. The recorded pose trajectory (`poses.txt`) proves the robot's
//! physical chassis passed through those 3D coordinates at a different time.

use std::collections::VecDeque;

use lingtu_map_io::common::{
    fast_floor_i64, fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet,
    LtMapPointXyz,
};

use crate::dufo::{LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform};

const CELL_M: f64 = 0.50;
const MAX_CELL: i32 = 1_000_000;
const CELL_BIAS: i64 = 1 << 20;
const MIN_TRAVEL_M: f64 = 0.50;
const INTERP_MIN_DIST_M: f64 = 0.05;
const INTERP_MAX_DIST_M: f64 = 1.50;
const INTERP_STEP_M: f64 = 0.12;
const CORE_HALF_WIDTH_M: f64 = 0.18;
const SHOULDER_HALF_WIDTH_M: f64 = 0.30;
const CORE_Z_ABOVE_M: f64 = 0.25;
const DEFAULT_Z_BELOW_M: f64 = 0.18;
const FLOOR_CLEARANCE_CORE_M: f64 = 0.16;
const FLOOR_CLEARANCE_HALO_M: f64 = 0.09;
const HALO_HOP_M: f64 = 0.22;
const HALO_MAX_XY_M: f64 = 0.42;
const HALO_Z_ABOVE_M: f64 = 1.45;
const STATIC_CORROB_R_M: f64 = 0.10;
const MIN_KF_SEPARATION: usize = 2;

const FLOAT_VOX_M: f64 = 0.10;
const FLOAT_CORRIDOR_OUTER_R: f32 = 1.15;
const FLOAT_SENSOR_FALLBACK_M: f32 = 0.39;
const MASK_CORRIDOR: u8 = 2;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PoseCorridorStats {
    pub evaluated: bool,
    pub skip_reason: String,
    pub poses: usize,
    pub samples: usize,
    pub core_removed: u64,
    pub halo_removed: u64,
    pub floating_removed: u64,
    pub removed: u64,
}

#[derive(Clone, Copy)]
struct PoseSample {
    xf: PoseTransform,
    kf_a: usize,
    kf_b: usize,
    // Max vertical grade |dz/ds| in body frame across adjacent trajectory segments;
    // prevents horizontal body-box overhang from carving stair treads/risers ahead or behind.
    local_grade: f64,
}

struct SpatialGrid {
    cells: FastHashMap<u64, (u32, u32)>,
    indices: Vec<u32>,
}

#[inline(always)]
fn cell_coord(v: f64) -> Option<i32> {
    if !v.is_finite() {
        return None;
    }
    let q = v * (1.0 / CELL_M);
    if q < -(MAX_CELL as f64) || q > MAX_CELL as f64 {
        return None;
    }
    Some(fast_floor_i64(q) as i32)
}

#[inline(always)]
fn pack_xyz(ix: i32, iy: i32, iz: i32) -> u64 {
    let x = (ix as i64 + CELL_BIAS) as u64;
    let y = (iy as i64 + CELL_BIAS) as u64;
    let z = (iz as i64 + CELL_BIAS) as u64;
    (x << 42) | (y << 21) | z
}

#[inline(always)]
fn world_to_local(xf: &PoseTransform, p: &LtMapDufoPointXyzi) -> [f64; 3] {
    let dx = p.x as f64 - xf.tx;
    let dy = p.y as f64 - xf.ty;
    let dz = p.z as f64 - xf.tz;
    [
        xf.r00 * dx + xf.r10 * dy + xf.r20 * dz,
        xf.r01 * dx + xf.r11 * dy + xf.r21 * dz,
        xf.r02 * dx + xf.r12 * dy + xf.r22 * dz,
    ]
}

fn segment_body_grade(xf: &PoseTransform, a: &LtMapDufoPose, b: &LtMapDufoPose) -> f64 {
    let dx = b.tx - a.tx;
    let dy = b.ty - a.ty;
    let dz = b.tz - a.tz;
    let lx = xf.r00 * dx + xf.r10 * dy + xf.r20 * dz;
    let ly = xf.r01 * dx + xf.r11 * dy + xf.r21 * dz;
    let lz = xf.r02 * dx + xf.r12 * dy + xf.r22 * dz;
    let horiz = lx.hypot(ly);
    if !horiz.is_finite() || !lz.is_finite() || horiz < 0.05 {
        return 0.0;
    }
    (lz.abs() / horiz).min(1.5)
}

fn local_body_grade(xf: &PoseTransform, poses: &[LtMapDufoPose], kf_a: usize, kf_b: usize) -> f64 {
    let lo = kf_a.saturating_sub(1);
    let hi = (kf_b + 1).min(poses.len().saturating_sub(1));
    let mut grade = 0.0_f64;
    for j in lo..hi {
        grade = grade.max(segment_body_grade(xf, &poses[j], &poses[j + 1]));
    }
    grade
}

fn interpolate_poses(poses: &[LtMapDufoPose]) -> (Vec<PoseSample>, f64) {
    let mut samples = Vec::with_capacity(poses.len() * 4);
    let mut total_travel = 0.0_f64;
    for (i, p0) in poses.iter().enumerate() {
        let xf = PoseTransform::from_pose(p0);
        let local_grade = local_body_grade(&xf, poses, i, i);
        samples.push(PoseSample {
            xf,
            kf_a: i,
            kf_b: i,
            local_grade,
        });
        let Some(p1) = poses.get(i + 1) else {
            continue;
        };
        let dx = p1.tx - p0.tx;
        let dy = p1.ty - p0.ty;
        let dz = p1.tz - p0.tz;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if !dist.is_finite() {
            continue;
        }
        total_travel += dist;
        if dist > INTERP_MIN_DIST_M && dist <= INTERP_MAX_DIST_M {
            let steps = (dist / INTERP_STEP_M).ceil() as usize;
            let dot = p0.qw * p1.qw + p0.qx * p1.qx + p0.qy * p1.qy + p0.qz * p1.qz;
            let sign = if dot < 0.0 { -1.0 } else { 1.0 };
            for s in 1..steps {
                let t = s as f64 / steps as f64;
                let u = 1.0 - t;
                let interp = LtMapDufoPose {
                    tx: p0.tx + t * dx,
                    ty: p0.ty + t * dy,
                    tz: p0.tz + t * dz,
                    qw: u * p0.qw + t * sign * p1.qw,
                    qx: u * p0.qx + t * sign * p1.qx,
                    qy: u * p0.qy + t * sign * p1.qy,
                    qz: u * p0.qz + t * sign * p1.qz,
                };
                let xf_i = PoseTransform::from_pose(&interp);
                let local_grade_i = local_body_grade(&xf_i, poses, i, i + 1);
                samples.push(PoseSample {
                    xf: xf_i,
                    kf_a: i,
                    kf_b: i + 1,
                    local_grade: local_grade_i,
                });
            }
        }
    }
    (samples, total_travel)
}

fn build_corridor_grid(
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    samples: &[PoseSample],
    pad_m: f64,
) -> SpatialGrid {
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for s in samples {
        min_p[0] = min_p[0].min(s.xf.tx);
        min_p[1] = min_p[1].min(s.xf.ty);
        min_p[2] = min_p[2].min(s.xf.tz);
        max_p[0] = max_p[0].max(s.xf.tx);
        max_p[1] = max_p[1].max(s.xf.ty);
        max_p[2] = max_p[2].max(s.xf.tz);
    }
    let lo = [
        (min_p[0] - pad_m) as f32,
        (min_p[1] - pad_m) as f32,
        (min_p[2] - pad_m) as f32,
    ];
    let hi = [
        (max_p[0] + pad_m) as f32,
        (max_p[1] + pad_m) as f32,
        (max_p[2] + pad_m) as f32,
    ];

    let mut entries: Vec<(u32, u32)> = Vec::new();
    let mut cell_ids: FastHashMap<u64, u32> = fast_map_with_capacity(4096);
    let mut cell_keys: Vec<u64> = Vec::with_capacity(4096);
    let mut cell_counts: Vec<u32> = Vec::with_capacity(4096);

    for (idx, p) in source.iter().enumerate() {
        if mask[idx] != 0
            || p.x < lo[0]
            || p.x > hi[0]
            || p.y < lo[1]
            || p.y > hi[1]
            || p.z < lo[2]
            || p.z > hi[2]
        {
            continue;
        }
        let (Some(ix), Some(iy), Some(iz)) =
            (cell_coord(p.x as f64), cell_coord(p.y as f64), cell_coord(p.z as f64))
        else {
            continue;
        };
        let key = pack_xyz(ix, iy, iz);
        let cid = match cell_ids.get(&key) {
            Some(&id) => id,
            None => {
                let id = cell_keys.len() as u32;
                cell_ids.insert(key, id);
                cell_keys.push(key);
                cell_counts.push(0);
                id
            }
        };
        cell_counts[cid as usize] += 1;
        entries.push((cid, idx as u32));
    }

    let mut cells: FastHashMap<u64, (u32, u32)> = fast_map_with_capacity(cell_keys.len());
    let mut write_pos: Vec<u32> = Vec::with_capacity(cell_keys.len());
    let mut cursor = 0u32;
    for (&key, &len) in cell_keys.iter().zip(cell_counts.iter()) {
        cells.insert(key, (cursor, len));
        write_pos.push(cursor);
        cursor += len;
    }
    let mut indices = vec![0u32; entries.len()];
    for (cid, pt_idx) in entries {
        let slot = &mut write_pos[cid as usize];
        indices[*slot as usize] = pt_idx;
        *slot += 1;
    }
    SpatialGrid { cells, indices }
}

impl SpatialGrid {
    #[inline(always)]
    fn cell_points(&self, ix: i32, iy: i32, iz: i32) -> &[u32] {
        match self.cells.get(&pack_xyz(ix, iy, iz)) {
            Some(&(start, len)) => &self.indices[start as usize..(start + len) as usize],
            None => &[],
        }
    }
}

fn build_point_kf(source_len: usize, frame_spans: &[(usize, usize)]) -> Vec<u32> {
    let mut point_kf = vec![u32::MAX; source_len];
    for (kf, &(start, end)) in frame_spans.iter().enumerate() {
        let end_clamped = end.min(source_len);
        for slot in &mut point_kf[start.min(end_clamped)..end_clamped] {
            *slot = kf as u32;
        }
    }
    point_kf
}

fn has_other_kf_support(
    grid: &SpatialGrid,
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    point_kf: &[u32],
    pt: &LtMapDufoPointXyzi,
    kf: u32,
) -> bool {
    let (Some(cx0), Some(cy0), Some(cz0)) = (
        cell_coord(pt.x as f64 - STATIC_CORROB_R_M),
        cell_coord(pt.y as f64 - STATIC_CORROB_R_M),
        cell_coord(pt.z as f64 - STATIC_CORROB_R_M),
    ) else {
        return true;
    };
    let (Some(cx1), Some(cy1), Some(cz1)) = (
        cell_coord(pt.x as f64 + STATIC_CORROB_R_M),
        cell_coord(pt.y as f64 + STATIC_CORROB_R_M),
        cell_coord(pt.z as f64 + STATIC_CORROB_R_M),
    ) else {
        return true;
    };
    let r2 = (STATIC_CORROB_R_M * STATIC_CORROB_R_M) as f32;
    for ix in cx0..=cx1 {
        for iy in cy0..=cy1 {
            for iz in cz0..=cz1 {
                for &k_u32 in grid.cell_points(ix, iy, iz) {
                    let k = k_u32 as usize;
                    if mask[k] != 0 || point_kf[k] == kf {
                        continue;
                    }
                    let q = &source[k];
                    let dx = q.x - pt.x;
                    let dy = q.y - pt.y;
                    let dz = q.z - pt.z;
                    if dx * dx + dy * dy + dz * dz <= r2 {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// Mark points inside the robot's swept pose corridor (and immediately connected
/// uncorroborated same-keyframe transient halo points) as removed (`mask[i] = 1`).
pub fn mark_pose_corridor(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    sensor_height_m: f64,
    frame_spans: Option<&[(usize, usize)]>,
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
) -> PoseCorridorStats {
    let mut stats = PoseCorridorStats {
        poses: poses.len(),
        ..PoseCorridorStats::default()
    };
    if poses.len() < 2 || source.is_empty() || source.len() != mask.len() {
        stats.skip_reason = "insufficient_poses".into();
        return stats;
    }
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        stats.skip_reason = "invalid_sensor_origin".into();
        return stats;
    }

    let (samples, total_travel) = interpolate_poses(poses);
    stats.samples = samples.len();
    if total_travel < MIN_TRAVEL_M {
        stats.skip_reason = "insufficient_travel".into();
        return stats;
    }
    stats.evaluated = true;

    let sx = sensor_origin[0] as f64;
    let sy = sensor_origin[1] as f64;
    let sz = sensor_origin[2] as f64;
    // Front-mounted sensors (`sx > 0`) imply a matching rear body overhang behind the base origin.
    let rear_extent = sx.abs().clamp(0.25, 0.42);
    let x_lo = sx.min(0.0) - rear_extent;
    let x_hi = (sx.max(0.0) + 0.15).max(0.25);
    let y_core_lo = sy.min(0.0) - CORE_HALF_WIDTH_M;
    let y_core_hi = sy.max(0.0) + CORE_HALF_WIDTH_M;
    let y_sh_lo = sy.min(0.0) - SHOULDER_HALF_WIDTH_M;
    let y_sh_hi = sy.max(0.0) + SHOULDER_HALF_WIDTH_M;
    let (z_below_core, z_below_halo) = if sensor_height_m.is_finite() && sensor_height_m > 0.24 {
        (
            (sensor_height_m - FLOOR_CLEARANCE_CORE_M).clamp(0.12, 0.32),
            (sensor_height_m - FLOOR_CLEARANCE_HALO_M).clamp(0.14, 0.38),
        )
    } else {
        (DEFAULT_Z_BELOW_M, DEFAULT_Z_BELOW_M + 0.04)
    };

    let box_rad = x_lo
        .abs()
        .max(x_hi.abs())
        .max(y_sh_lo.abs())
        .max(y_sh_hi.abs())
        .max((sz - z_below_core).abs())
        .max((sz + CORE_Z_ABOVE_M).abs())
        + 0.05;
    let grid_pad = box_rad + HALO_MAX_XY_M + HALO_Z_ABOVE_M + STATIC_CORROB_R_M;
    let grid = build_corridor_grid(source, mask, &samples, grid_pad);
    if grid.indices.is_empty() {
        return stats;
    }

    let point_kf = frame_spans.map(|spans| build_point_kf(source.len(), spans));
    // Stage 1: mark points strictly inside the swept core corridor (from a different keyframe).
    // Keep temporary marker `MASK_CORRIDOR` during Stages 1-3 so corroboration checks ignore
    // already-removed corridor points.
    let mut seeds: Vec<(u32, u32, usize)> = Vec::new();

    for (s_idx, sample) in samples.iter().enumerate() {
        let xf = &sample.xf;
        let (Some(cx0), Some(cy0), Some(cz0)) = (
            cell_coord(xf.tx - box_rad),
            cell_coord(xf.ty - box_rad),
            cell_coord(xf.tz - box_rad),
        ) else {
            continue;
        };
        let (Some(cx1), Some(cy1), Some(cz1)) = (
            cell_coord(xf.tx + box_rad),
            cell_coord(xf.ty + box_rad),
            cell_coord(xf.tz + box_rad),
        ) else {
            continue;
        };
        for ix in cx0..=cx1 {
            for iy in cy0..=cy1 {
                for iz in cz0..=cz1 {
                    for &idx_u32 in grid.cell_points(ix, iy, iz) {
                        let idx = idx_u32 as usize;
                        if mask[idx] != 0 {
                            continue;
                        }
                        if let Some(ref pkf) = point_kf {
                            let kf = pkf[idx] as usize;
                            if kf.abs_diff(sample.kf_a) < MIN_KF_SEPARATION
                                || kf.abs_diff(sample.kf_b) < MIN_KF_SEPARATION
                            {
                                continue;
                            }
                        }
                        let loc = world_to_local(xf, &source[idx]);
                        let zs = loc[2] - sz;
                        let slope_lift = loc[0].abs() * sample.local_grade;
                        if loc[0] < x_lo
                            || loc[0] > x_hi
                            || zs < -z_below_core + slope_lift
                            || zs > CORE_Z_ABOVE_M
                        {
                            continue;
                        }
                        let in_core = loc[1] >= y_core_lo && loc[1] <= y_core_hi;
                        let in_uncorroborated_shoulder = !in_core
                            && loc[1] >= y_sh_lo
                            && loc[1] <= y_sh_hi
                            && point_kf.as_ref().is_some_and(|pkf| {
                                !has_other_kf_support(&grid, source, mask, pkf, &source[idx], pkf[idx])
                            });
                        if in_core || in_uncorroborated_shoulder {
                            mask[idx] = MASK_CORRIDOR;
                            stats.core_removed += 1;
                            if let Some(ref pkf) = point_kf {
                                seeds.push((idx_u32, pkf[idx], s_idx));
                            }
                        }
                    }
                }
            }
        }
    }

    // Stage 2: complete immediately attached single-keyframe limbs/shoulders of the
    // exact same transient scan without touching multi-frame walls, handrails, or treads.
    if let Some(ref pkf) = point_kf {
        let hop2 = (HALO_HOP_M * HALO_HOP_M) as f32;
        let max_xy2 = (HALO_MAX_XY_M * HALO_MAX_XY_M) as f32;
        let mut queue: VecDeque<(u32, u32, usize, [f32; 2])> = VecDeque::with_capacity(seeds.len());
        for (idx_u32, kf, s_idx) in seeds {
            let p = &source[idx_u32 as usize];
            queue.push_back((idx_u32, kf, s_idx, [p.x, p.y]));
        }
        while let Some((cur_u32, kf, s_idx, seed_xy)) = queue.pop_front() {
            let cur = &source[cur_u32 as usize];
            let xf = &samples[s_idx].xf;
            let (Some(cx0), Some(cy0), Some(cz0)) = (
                cell_coord(cur.x as f64 - HALO_HOP_M),
                cell_coord(cur.y as f64 - HALO_HOP_M),
                cell_coord(cur.z as f64 - HALO_HOP_M),
            ) else {
                continue;
            };
            let (Some(cx1), Some(cy1), Some(cz1)) = (
                cell_coord(cur.x as f64 + HALO_HOP_M),
                cell_coord(cur.y as f64 + HALO_HOP_M),
                cell_coord(cur.z as f64 + HALO_HOP_M),
            ) else {
                continue;
            };
            for ix in cx0..=cx1 {
                for iy in cy0..=cy1 {
                    for iz in cz0..=cz1 {
                        for &nb_u32 in grid.cell_points(ix, iy, iz) {
                            let nb = nb_u32 as usize;
                            if mask[nb] != 0 || pkf[nb] != kf {
                                continue;
                            }
                            let q = &source[nb];
                            let dx = q.x - cur.x;
                            let dy = q.y - cur.y;
                            let dz = q.z - cur.z;
                            if dx * dx + dy * dy + dz * dz > hop2 {
                                continue;
                            }
                            let sx_d = q.x - seed_xy[0];
                            let sy_d = q.y - seed_xy[1];
                            if sx_d * sx_d + sy_d * sy_d > max_xy2 {
                                continue;
                            }
                            let loc = world_to_local(xf, q);
                            let zs = loc[2] - sz;
                            let slope_lift = loc[0].abs() * samples[s_idx].local_grade;
                            if zs < -z_below_halo + slope_lift || zs > HALO_Z_ABOVE_M {
                                continue;
                            }
                            if has_other_kf_support(&grid, source, mask, pkf, q, kf) {
                                continue;
                            }
                            mask[nb] = MASK_CORRIDOR;
                            stats.halo_removed += 1;
                            queue.push_back((nb_u32, kf, s_idx, seed_xy));
                        }
                    }
                }
            }
        }
    }

    // Stage 3: pure-3D voxel-topology cleanup of floating operator torsos and isolated
    // mid-air ghost specks directly over the walked corridor (catches multi-frame /
    // stop-point / patchless ghosts that Stages 1-2 cannot single-frame isolate).
    let sample_xyz: Vec<[f64; 3]> = samples
        .iter()
        .map(|s| [s.xf.tx, s.xf.ty, s.xf.tz])
        .collect();
    stats.floating_removed =
        mark_floating_corridor_ghosts(&sample_xyz, sensor_height_m, source, mask);

    for m in mask.iter_mut() {
        if *m == MASK_CORRIDOR {
            *m = 1;
        }
    }
    stats.removed = stats.core_removed + stats.halo_removed + stats.floating_removed;
    stats
}

#[inline(always)]
fn vox_coord(v: f64) -> Option<i32> {
    if !v.is_finite() {
        return None;
    }
    let c = (v / FLOAT_VOX_M).floor() as i64;
    if c < -(MAX_CELL as i64) || c > MAX_CELL as i64 {
        return None;
    }
    Some(c as i32)
}

#[inline(always)]
fn pack_vox_xy(cx: i32, cy: i32) -> u64 {
    ((cx as i64 + CELL_BIAS) as u64) << 32 | ((cy as i64 + CELL_BIAS) as u64)
}

#[inline(always)]
fn try_pack_vox(cx: i32, cy: i32, cz: i32) -> Option<u64> {
    if cx.abs() > MAX_CELL || cy.abs() > MAX_CELL || cz.abs() > MAX_CELL {
        return None;
    }
    Some(pack_xyz(cx, cy, cz))
}

#[inline(always)]
fn has_close_lower(mean_z: &[f32], col_start: usize, k: usize) -> bool {
    let z = mean_z[k];
    for j in (col_start..k).rev() {
        let dz = z - mean_z[j];
        if dz > 0.45 {
            break;
        }
        if dz >= 0.05 {
            return true;
        }
    }
    false
}

/// Dense-sample 3D trajectory positions so every segment step is <= 0.10 m.
fn densify_xyz(poses: &[[f64; 3]]) -> (Vec<[f64; 3]>, f64) {
    let mut out = Vec::with_capacity(poses.len() * 4);
    let mut total_travel = 0.0_f64;
    for (i, &a) in poses.iter().enumerate() {
        if !a.iter().all(|v| v.is_finite()) {
            continue;
        }
        out.push(a);
        let Some(&b) = poses.get(i + 1) else {
            continue;
        };
        if !b.iter().all(|v| v.is_finite()) {
            continue;
        }
        let d3 = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
        total_travel += d3;
        if d3 > 0.10 && d3 <= 1.80 {
            let steps = (d3 / 0.10).ceil() as usize;
            for s in 1..steps {
                let t = s as f64 / steps as f64;
                out.push([
                    a[0] + (b[0] - a[0]) * t,
                    a[1] + (b[1] - a[1]) * t,
                    a[2] + (b[2] - a[2]) * t,
                ]);
            }
        }
    }
    (out, total_travel)
}

#[derive(Clone, Copy)]
struct FloatVox {
    cx: i32,
    cy: i32,
    cz: i32,
    min_z: f32,
    max_z: f32,
}

/// Pure-3D voxel-topology filter removing floating operator torsos and isolated
/// mid-air ghost fragments suspended directly over the walked trajectory corridor.
/// Preserves grounded walls, furniture, floors, ceilings, door lintels, and stairs.
pub(crate) fn mark_floating_corridor_ghosts(
    samples: &[[f64; 3]],
    sensor_height_hint: f64,
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
) -> u64 {
    if samples.len() < 2 || source.is_empty() || source.len() != mask.len() {
        return 0;
    }

    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for s in samples {
        for ax in 0..3 {
            min_p[ax] = min_p[ax].min(s[ax]);
            max_p[ax] = max_p[ax].max(s[ax]);
        }
    }
    let xy_pad = f64::from(FLOAT_CORRIDOR_OUTER_R) + 0.35;
    let lo = [
        (min_p[0] - xy_pad) as f32,
        (min_p[1] - xy_pad) as f32,
        (min_p[2] - 1.50) as f32,
    ];
    let hi = [
        (max_p[0] + xy_pad) as f32,
        (max_p[1] + xy_pad) as f32,
        (max_p[2] + 2.60) as f32,
    ];

    // Voxelize surviving points inside corridor AABB into 0.10 m cells.
    struct Acc {
        cx: i32,
        cy: i32,
        cz: i32,
        min_z: f32,
        max_z: f32,
        sum_z: f64,
        count: u32,
    }
    let mut acc_map: FastHashMap<u64, u32> = fast_map_with_capacity(8192);
    let mut accs: Vec<Acc> = Vec::with_capacity(8192);
    let mut pt_refs: Vec<(u32, u32)> = Vec::new();
    for (pt_idx, p) in source.iter().enumerate() {
        if mask[pt_idx] != 0
            || p.x < lo[0]
            || p.x > hi[0]
            || p.y < lo[1]
            || p.y > hi[1]
            || p.z < lo[2]
            || p.z > hi[2]
        {
            continue;
        }
        let (Some(cx), Some(cy), Some(cz)) = (
            vox_coord(p.x as f64),
            vox_coord(p.y as f64),
            vox_coord(p.z as f64),
        ) else {
            continue;
        };
        let key = pack_xyz(cx, cy, cz);
        let aid = match acc_map.get(&key) {
            Some(&id) => {
                let a = &mut accs[id as usize];
                a.min_z = a.min_z.min(p.z);
                a.max_z = a.max_z.max(p.z);
                a.sum_z += p.z as f64;
                a.count += 1;
                id
            }
            None => {
                let id = accs.len() as u32;
                acc_map.insert(key, id);
                accs.push(Acc {
                    cx,
                    cy,
                    cz,
                    min_z: p.z,
                    max_z: p.z,
                    sum_z: p.z as f64,
                    count: 1,
                });
                id
            }
        };
        pt_refs.push((aid, pt_idx as u32));
    }
    let n = accs.len();
    if n == 0 {
        return 0;
    }

    // Sort voxels lexicographically by (cx, cy, cz) and remap acc_id -> sorted voxel index.
    let mut order: Vec<u32> = (0..n as u32).collect();
    order.sort_unstable_by_key(|&i| {
        let a = &accs[i as usize];
        (a.cx, a.cy, a.cz)
    });
    let mut old_to_new = vec![0u32; n];
    let mut vox: Vec<FloatVox> = Vec::with_capacity(n);
    let mut vox_mean_z: Vec<f32> = Vec::with_capacity(n);
    let mut vox_map: FastHashMap<u64, u32> = fast_map_with_capacity(n);
    for (new_i, &old_i) in order.iter().enumerate() {
        old_to_new[old_i as usize] = new_i as u32;
        let a = &accs[old_i as usize];
        let mz = (a.sum_z / a.count.max(1) as f64) as f32;
        vox.push(FloatVox {
            cx: a.cx,
            cy: a.cy,
            cz: a.cz,
            min_z: a.min_z,
            max_z: a.max_z,
        });
        vox_mean_z.push(mz);
        vox_map.insert(pack_xyz(a.cx, a.cy, a.cz), new_i as u32);
    }

    let mut cols: Vec<(i32, i32, u32, u32)> = Vec::new();
    let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(n / 4 + 16);
    let mut i = 0usize;
    while i < n {
        let (cx, cy) = (vox[i].cx, vox[i].cy);
        let mut j = i + 1;
        while j < n && vox[j].cx == cx && vox[j].cy == cy {
            j += 1;
        }
        let cid = cols.len() as u32;
        cols.push((cx, cy, i as u32, j as u32));
        col_map.insert(pack_vox_xy(cx, cy), cid);
        i = j;
    }

    // Estimate sensor height above ground from floor returns under trajectory poses.
    let sensor_h: f32 = if sensor_height_hint.is_finite()
        && sensor_height_hint >= 0.20
        && sensor_height_hint <= 0.85
    {
        sensor_height_hint as f32
    } else {
        let step = (samples.len() / 160).max(1);
        let mut offsets: Vec<f32> = Vec::with_capacity(160);
        for s in samples.iter().step_by(step) {
            let (Some(cx0), Some(cy0)) = (vox_coord(s[0]), vox_coord(s[1])) else {
                continue;
            };
            let pz = s[2] as f32;
            let mut best_gz: Option<f32> = None;
            for dx in -2..=2 {
                for dy in -2..=2 {
                    let Some(&cidx) = col_map.get(&pack_vox_xy(cx0 + dx, cy0 + dy)) else {
                        continue;
                    };
                    let (_, _, cs, ce) = cols[cidx as usize];
                    for k in cs as usize..ce as usize {
                        let gz = vox_mean_z[k];
                        if gz >= pz - 0.15 || gz <= pz - 1.20 {
                            continue;
                        }
                        if !has_close_lower(&vox_mean_z, cs as usize, k) {
                            best_gz = Some(best_gz.map_or(gz, |b| b.max(gz)));
                        }
                    }
                }
            }
            if let Some(gz) = best_gz {
                let h = pz - gz;
                if (0.20..=0.85).contains(&h) {
                    offsets.push(h);
                }
            }
        }
        if offsets.len() >= 3 {
            offsets.sort_unstable_by(|a, b| a.total_cmp(b));
            offsets[offsets.len() / 2].clamp(0.22, 0.75)
        } else {
            FLOAT_SENSOR_FALLBACK_M
        }
    };

    // Project walked trajectory proximity onto existing occupied columns.
    let r_cells = (f64::from(FLOAT_CORRIDOR_OUTER_R) / FLOAT_VOX_M).ceil() as i32;
    let mut probe_gz: Vec<f32> = Vec::with_capacity(32);
    let mut col_traj: FastHashMap<u32, Vec<(f32, f32, f32, f32)>> =
        fast_map_with_capacity((samples.len() * 8).min(cols.len()));
    for &[sx, sy, sz] in samples {
        let (Some(cx0), Some(cy0)) = (vox_coord(sx), vox_coord(sy)) else {
            continue;
        };
        let mut fz = sz as f32 - sensor_h;
        let pz = sz as f32;
        probe_gz.clear();
        for dx in -2..=2 {
            for dy in -2..=2 {
                let Some(&cidx) = col_map.get(&pack_vox_xy(cx0 + dx, cy0 + dy)) else {
                    continue;
                };
                let (_, _, cs, ce) = cols[cidx as usize];
                for k in cs as usize..ce as usize {
                    let gz = vox_mean_z[k];
                    if gz < fz - 0.50 || gz > pz + 0.10 {
                        continue;
                    }
                    if !has_close_lower(&vox_mean_z, cs as usize, k) {
                        probe_gz.push(gz);
                    }
                }
            }
        }
        let gz_ref = if !probe_gz.is_empty() {
            probe_gz.sort_unstable_by(|a, b| a.total_cmp(b));
            let gz = probe_gz[probe_gz.len() / 2];
            if gz > fz + 0.12 {
                if pz - gz < 0.20 {
                    continue;
                }
                fz = fz.max(gz);
            }
            gz.max(fz)
        } else {
            fz
        };
        for dx in -r_cells..=r_cells {
            for dy in -r_cells..=r_cells {
                let cx = cx0 + dx;
                let cy = cy0 + dy;
                let Some(&cidx) = col_map.get(&pack_vox_xy(cx, cy)) else {
                    continue;
                };
                let wx = (cx as f64 + 0.5) * FLOAT_VOX_M;
                let wy = (cy as f64 + 0.5) * FLOAT_VOX_M;
                let dxy = (wx - sx).hypot(wy - sy) as f32;
                if dxy > FLOAT_CORRIDOR_OUTER_R {
                    continue;
                }
                let list = col_traj.entry(cidx).or_default();
                if let Some(entry) = list.iter_mut().find(|e| (e.1 - fz).abs() < 1.50) {
                    if dxy < entry.0 {
                        *entry = (dxy, fz, pz, gz_ref);
                    }
                } else {
                    list.push((dxy, fz, pz, gz_ref));
                }
            }
        }
    }
    if col_traj.is_empty() {
        return 0;
    }

    let mut vox_removed = vec![false; n];
    let mut vox_fz = vec![0.0_f32; n];
    let mut cand_dxy = vec![f32::INFINITY; n];
    let mut cand_fz = vec![0.0_f32; n];

    // Zone 1: physical robot body core strictly along the walked trajectory.
    for (&cidx, entries) in &col_traj {
        let (_, _, cs, ce) = cols[cidx as usize];
        let col_start = cs as usize;
        for &(dxy, fz, pz, gz_ref) in entries {
            if dxy > 0.25 {
                continue;
            }
            let zone1_hi = (pz + 0.12).min(fz + 0.55);
            for k in col_start..ce as usize {
                let v = &vox[k];
                if v.min_z >= fz + 0.12 && v.max_z <= zone1_hi {
                    if k == col_start && v.max_z <= gz_ref + 0.08 {
                        continue;
                    }
                    vox_removed[k] = true;
                    vox_fz[k] = fz;
                }
            }
        }
    }

    // Check vertical contiguity (<= 2-voxel gap) against non-removed floor or ceiling structure.
    let voxel_attached = |cidx: u32, k: usize, fz: f32, removed_ref: &[bool]| -> bool {
        let (_, _, cs, ce) = cols[cidx as usize];
        let cs = cs as usize;
        let ce = ce as usize;
        let is_low = |j: usize| {
            !removed_ref[j] && vox[j].max_z > fz + 0.12 && vox[j].min_z < fz + 0.35
        };
        let is_hi = |j: usize| {
            !removed_ref[j] && vox[j].max_z > fz + 1.80 && vox[j].min_z < fz + 2.05
        };
        if is_low(k) || is_hi(k) {
            return true;
        }
        let mut j = k;
        while j > cs {
            if vox[j].cz - vox[j - 1].cz > 2 {
                break;
            }
            j -= 1;
            if removed_ref[j] {
                break;
            }
            if is_low(j) {
                return true;
            }
        }
        let mut j = k;
        while j + 1 < ce {
            if vox[j + 1].cz - vox[j].cz > 2 {
                break;
            }
            j += 1;
            if removed_ref[j] {
                break;
            }
            if is_hi(j) {
                return true;
            }
        }
        false
    };

    // Mark Zone 2 floating candidates after Zone 1 core carving.
    for (&cidx, entries) in &col_traj {
        let (_, _, cs, ce) = cols[cidx as usize];
        for &(dxy, fz, _, _) in entries {
            for k in cs as usize..ce as usize {
                if vox_removed[k] {
                    continue;
                }
                let v = &vox[k];
                if v.min_z >= fz + 0.28
                    && v.max_z <= fz + 1.85
                    && dxy < cand_dxy[k]
                    && !voxel_attached(cidx, k, fz, &vox_removed)
                {
                    cand_dxy[k] = dxy;
                    cand_fz[k] = fz;
                }
            }
        }
    }

    // Zone 2: 26-connected floating operator torso & isolated mid-air speck BFS.
    let mut seen = vec![false; n];
    let mut queue: Vec<usize> = Vec::with_capacity(256);
    let mut members: Vec<usize> = Vec::with_capacity(256);
    let mut xy_seen: FastHashSet<u64> = fast_set_with_capacity(128);
    let mut torso_shadow: FastHashMap<u64, f32> = fast_map_with_capacity(128);

    for seed in 0..n {
        if !cand_dxy[seed].is_finite() || seen[seed] || vox_removed[seed] {
            continue;
        }
        queue.clear();
        members.clear();
        xy_seen.clear();
        seen[seed] = true;
        queue.push(seed);
        let mut q_head = 0usize;
        let mut min_dxy = f32::INFINITY;
        let mut rel_lo = f32::INFINITY;
        let mut rel_hi = f32::NEG_INFINITY;
        let mut outer_contacts = 0usize;
        let mut touches_ceil_above = 0usize;
        let mut touches_floor_below = 0usize;
        let mut touches_solid_wall6 = 0usize;
        let mut too_large = false;

        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            members.push(u);
            if members.len() > 4000 {
                too_large = true;
                break;
            }
            let c = vox[u];
            let fz = cand_fz[u];
            xy_seen.insert(pack_vox_xy(c.cx, c.cy));
            min_dxy = min_dxy.min(cand_dxy[u]);
            rel_lo = rel_lo.min(c.min_z - fz);
            rel_hi = rel_hi.max(c.max_z - fz);

            let mut u_touch_wall6 = false;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let Some(key) = try_pack_vox(c.cx + dx, c.cy + dy, c.cz + dz) else {
                            continue;
                        };
                        let Some(&nb_u32) = vox_map.get(&key) else {
                            continue;
                        };
                        let nb = nb_u32 as usize;
                        if vox_removed[nb] {
                            continue;
                        }
                        if cand_dxy[nb].is_finite() {
                            if !seen[nb] {
                                seen[nb] = true;
                                queue.push(nb);
                            }
                        } else {
                            let nb_v = vox[nb];
                            if nb_v.max_z > fz + 1.80 {
                                touches_ceil_above += 1;
                            }
                            if dx == 0
                                && dy == 0
                                && dz < 0
                                && nb_v.max_z > fz + 0.08
                                && nb_v.max_z < fz + 0.35
                            {
                                touches_floor_below += 1;
                            }
                            let nb_col = col_map.get(&pack_vox_xy(c.cx + dx, c.cy + dy)).copied();
                            let in_corridor = nb_col.is_some_and(|ci| {
                                col_traj.get(&ci).is_some_and(|lst| {
                                    lst.iter().any(|e| (e.1 - fz).abs() < 1.50)
                                })
                            });
                            if !in_corridor
                                && nb_v.min_z >= fz + 0.28
                                && nb_v.max_z <= fz + 1.85
                            {
                                outer_contacts += 1;
                            }
                            if dx.abs() + dy.abs() + dz.abs() == 1 {
                                if let Some(ci) = nb_col {
                                    if voxel_attached(ci, nb, fz, &vox_removed) {
                                        u_touch_wall6 = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if u_touch_wall6 {
                touches_solid_wall6 += 1;
            }
        }
        if too_large {
            while q_head < queue.len() {
                let u = queue[q_head];
                q_head += 1;
                let c = vox[u];
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if dx == 0 && dy == 0 && dz == 0 {
                                continue;
                            }
                            if let Some(key) = try_pack_vox(c.cx + dx, c.cy + dy, c.cz + dz) {
                                if let Some(&nb_u32) = vox_map.get(&key) {
                                    let nb = nb_u32 as usize;
                                    if cand_dxy[nb].is_finite() && !seen[nb] {
                                        seen[nb] = true;
                                        queue.push(nb);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            continue;
        }
        let sz = members.len();
        let vox_per_col = sz as f32 / xy_seen.len().max(1) as f32;
        let wall_ratio = touches_solid_wall6 as f32 / sz.max(1) as f32;
        let outer_ratio = outer_contacts as f32 / sz.max(1) as f32;
        let is_operator_torso = sz >= 8
            && min_dxy <= 0.65
            && outer_contacts <= 10
            && outer_ratio <= 0.08
            && touches_ceil_above == 0
            && touches_floor_below == 0
            && rel_lo >= 0.28
            && rel_hi <= 1.85
            && rel_hi >= 1.15
            && rel_hi - rel_lo >= 0.45
            && vox_per_col >= 1.3
            && wall_ratio <= 0.25;
        let is_floating_speck = sz > 0
            && sz <= 12
            && xy_seen.len() <= 6
            && min_dxy <= 0.25
            && outer_contacts == 0
            && touches_ceil_above == 0
            && touches_floor_below == 0
            && touches_solid_wall6 == 0
            && rel_lo >= 0.28
            && rel_hi <= 1.85;
        if is_operator_torso || is_floating_speck {
            for &u in &members {
                vox_removed[u] = true;
                vox_fz[u] = cand_fz[u];
            }
            if is_operator_torso {
                for &u in &members {
                    let c = vox[u];
                    let fz = cand_fz[u];
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            torso_shadow.entry(pack_vox_xy(c.cx + dx, c.cy + dy)).or_insert(fz);
                        }
                    }
                }
            }
        }
    }

    // Sweep isolated lower-leg/ankle stubs directly underneath removed operator torsos
    // (dxy outside Zone 1 core), while aborting if the component extends into a wall or desk.
    if !torso_shadow.is_empty() {
        let mut stub_seen = vec![false; n];
        for (&xy_key, &fz) in &torso_shadow {
            let Some(&cidx) = col_map.get(&xy_key) else {
                continue;
            };
            let (_, _, cs, ce) = cols[cidx as usize];
            for seed in cs as usize..ce as usize {
                if vox_removed[seed] || stub_seen[seed] {
                    continue;
                }
                let sv = vox[seed];
                if sv.min_z < fz + 0.12 || sv.max_z > fz + 0.85 {
                    continue;
                }
                queue.clear();
                members.clear();
                xy_seen.clear();
                stub_seen[seed] = true;
                queue.push(seed);
                let mut q_head = 0usize;
                let mut attached_to_static = false;
                while q_head < queue.len() {
                    let u = queue[q_head];
                    q_head += 1;
                    let c = vox[u];
                    if c.max_z > fz + 0.90 {
                        attached_to_static = true;
                        break;
                    }
                    members.push(u);
                    xy_seen.insert(pack_vox_xy(c.cx, c.cy));
                    if members.len() > 28 || xy_seen.len() > 12 {
                        attached_to_static = true;
                        break;
                    }
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                if dx == 0 && dy == 0 && dz == 0 {
                                    continue;
                                }
                                let Some(key) = try_pack_vox(c.cx + dx, c.cy + dy, c.cz + dz) else {
                                    continue;
                                };
                                let Some(&nb_u32) = vox_map.get(&key) else {
                                    continue;
                                };
                                let nb = nb_u32 as usize;
                                if vox_removed[nb] || stub_seen[nb] {
                                    continue;
                                }
                                let nb_v = vox[nb];
                                // Stay above the floor slab so the floor itself never connects stubs.
                                if nb_v.max_z < fz + 0.12 {
                                    continue;
                                }
                                stub_seen[nb] = true;
                                queue.push(nb);
                            }
                        }
                    }
                }
                if !attached_to_static {
                    let outside_shadow = xy_seen
                        .iter()
                        .filter(|k| !torso_shadow.contains_key(k))
                        .count();
                    if outside_shadow <= 2 {
                        for &u in &members {
                            vox_removed[u] = true;
                            vox_fz[u] = fz;
                        }
                    }
                }
            }
        }
    }

    let mut removed = 0u64;
    for (aid, pt_idx) in pt_refs {
        let vid = old_to_new[aid as usize] as usize;
        if !vox_removed[vid] {
            continue;
        }
        let idx = pt_idx as usize;
        if mask[idx] == 0 && source[idx].z >= vox_fz[vid] + 0.10 {
            mask[idx] = MASK_CORRIDOR;
            removed += 1;
        }
    }
    removed
}

/// In-place floating operator-ghost pruning for XYZ point clouds when only a
/// saved `map.pcd` and trajectory poses (`poses.txt` / `trajectory.txt`) are
/// available (e.g. patchless snapshot saves or direct map cleanup).
pub fn prune_floating_corridor_ghosts_xyz(
    points: &mut Vec<LtMapPointXyz>,
    poses: &[[f64; 3]],
    sensor_height_hint: f64,
) -> PoseCorridorStats {
    let mut stats = PoseCorridorStats {
        poses: poses.len(),
        ..PoseCorridorStats::default()
    };
    if poses.len() < 2 || points.is_empty() {
        stats.skip_reason = "insufficient_poses".into();
        return stats;
    }
    let (samples, total_travel) = densify_xyz(poses);
    stats.samples = samples.len();
    if total_travel < MIN_TRAVEL_M {
        stats.skip_reason = "insufficient_travel".into();
        return stats;
    }
    stats.evaluated = true;
    let source: Vec<LtMapDufoPointXyzi> = points
        .iter()
        .map(|p| LtMapDufoPointXyzi {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: 0.0,
        })
        .collect();
    let mut mask = vec![0u8; source.len()];
    let removed = mark_floating_corridor_ghosts(&samples, sensor_height_hint, &source, &mut mask);
    if removed > 0 {
        let mut write = 0usize;
        for read in 0..points.len() {
            if mask[read] == 0 {
                points[write] = points[read];
                write += 1;
            }
        }
        points.truncate(write);
    }
    stats.floating_removed = removed;
    stats.removed = removed;
    stats
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtMapDufoPointXyzi {
        LtMapDufoPointXyzi {
            x,
            y,
            z,
            intensity: 1.0,
        }
    }

    fn pose(tx: f64, ty: f64, tz: f64) -> LtMapDufoPose {
        LtMapDufoPose {
            tx,
            ty,
            tz,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
        }
    }

    // Trailing operator observed by a later keyframe inside the robot's swept path
    // is removed (core + uncorroborated same-kf limb), while floor, multi-frame wall,
    // ceiling, and own-frame returns remain intact.
    #[test]
    fn pose_corridor_carves_operator_keeps_static() {
        let poses = vec![
            pose(0.0, 0.0, 0.39),
            pose(0.4, 0.0, 0.39),
            pose(0.8, 0.0, 0.39),
            pose(1.2, 0.0, 0.39),
            pose(1.6, 0.0, 0.39),
        ];
        let sensor_origin = [0.40_f32, 0.0, 0.06];
        let mut source = Vec::new();
        let mut spans = Vec::new();

        // Frames 0..4 observe static floor (z=0.0), wall (y=0.45), doorframe (x=0.8, y=-0.28),
        // and ceiling (z=2.2).
        for k in 0..4 {
            let start = source.len();
            source.push(pt(0.4, 0.0, 0.0)); // floor directly under robot
            source.push(pt(0.4, 0.45, 0.45)); // static wall beside corridor
            source.push(pt(0.8, -0.28, 0.45)); // multi-frame doorframe in shoulder band
            source.push(pt(0.4, 0.0, 2.2)); // ceiling
            if k == 1 {
                // Own-frame point inside frame 1's own box must not be carved by frame 1.
                source.push(pt(0.4, 0.0, 0.45));
            }
            spans.push((start, source.len()));
        }
        // Frame 4 looks back at x=0.4 (traversed at frame 1) and scans a trailing operator:
        // core torso at (0.4, 0.05, 0.45), shoulder at (0.4, 0.24, 0.45), knee (0.4, 0.05, 0.28),
        // ankle (0.4, 0.05, 0.12), uncorroborated shoulder ghost at (0.8, +0.28, 0.45),
        // plus a point near the multi-frame wall at (0.4, 0.38, 0.45).
        let f4_start = source.len();
        let idx_torso = source.len();
        source.push(pt(0.4, 0.05, 0.45));
        let idx_shoulder = source.len();
        source.push(pt(0.4, 0.24, 0.45));
        let idx_knee = source.len();
        source.push(pt(0.4, 0.05, 0.28));
        let idx_ankle = source.len();
        source.push(pt(0.4, 0.05, 0.12));
        let idx_outer_ghost = source.len();
        source.push(pt(0.8, 0.28, 0.45));
        let idx_f4_wall = source.len();
        source.push(pt(0.4, 0.38, 0.45));
        spans.push((f4_start, source.len()));

        let mut mask = vec![0u8; source.len()];
        let stats = mark_pose_corridor(
            &poses,
            sensor_origin,
            0.45,
            Some(&spans),
            &source,
            &mut mask,
        );
        assert!(stats.evaluated);
        assert_eq!(mask[idx_torso], 1, "operator torso in swept corridor must be removed");
        assert_eq!(mask[idx_shoulder], 1, "same-kf uncorroborated shoulder must be removed");
        assert_eq!(mask[idx_knee], 1, "same-kf uncorroborated knee must be removed");
        assert_eq!(mask[idx_ankle], 1, "same-kf uncorroborated ankle above floor must be removed");
        assert_eq!(mask[idx_outer_ghost], 1, "single-kf ghost in shoulder band must be removed");
        assert_eq!(mask[idx_f4_wall], 0, "point corroborated by multi-frame wall must survive");
        // Verify floor, static wall, multi-frame doorframe, and ceiling all survived.
        for (i, p) in source.iter().enumerate() {
            if p.z < 0.05 || p.z > 2.0 || p.y > 0.35 || p.y < -0.25 {
                assert_eq!(mask[i], 0, "static point idx={i} ({p:?}) should survive");
            }
        }
    }

    // Stationary scans (travel < 0.5 m) skip corridor carving completely.
    #[test]
    fn pose_corridor_skips_stationary() {
        let poses = vec![pose(0.0, 0.0, 0.4), pose(0.05, 0.0, 0.4)];
        let source = vec![pt(0.0, 0.0, 0.4)];
        let mut mask = vec![0u8];
        let stats = mark_pose_corridor(&poses, [0.0; 3], 0.45, None, &source, &mut mask);
        assert!(!stats.evaluated);
        assert_eq!(stats.skip_reason, "insufficient_travel");
        assert_eq!(mask[0], 0);
    }

    // NaN/Inf points, flat-to-stair entry, ascending/descending stairs, and a degenerate
    // zero-quaternion pose must not panic or carve real stair treads/risers while still
    // removing a trailing operator walking behind the robot on the stairs.
    #[test]
    fn stress_pose_corridor_stairs_and_nan() {
        let mut poses = vec![
            pose(-0.70, 0.0, 0.39),
            pose(-0.35, 0.0, 0.39),
        ];
        for i in 0..8 {
            poses.push(LtMapDufoPose {
                tx: i as f64 * 0.35,
                ty: 0.0,
                tz: 0.39 + i as f64 * 0.18,
                qw: if i == 3 { 0.0 } else { 1.0 },
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
            });
        }
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut tread_idx = Vec::new();
        for k in 0..9 {
            let start = source.len();
            // Flat approach floor plus stair treads and vertical risers.
            tread_idx.push(source.len());
            source.push(pt(-0.35, 0.0, 0.0));
            for s in 0..8 {
                tread_idx.push(source.len());
                source.push(pt(s as f32 * 0.35, 0.0, s as f32 * 0.18));
                if s > 0 {
                    tread_idx.push(source.len());
                    source.push(pt(s as f32 * 0.35 - 0.08, 0.0, s as f32 * 0.18 - 0.05));
                }
            }
            if k == 2 {
                source.push(pt(f32::NAN, 0.0, 0.5));
                source.push(pt(1.0, f32::INFINITY, 0.5));
            }
            spans.push((start, source.len()));
        }
        // Final frame observes a trailing operator standing inside step-2's swept stair corridor.
        let f_last = source.len();
        let op_idx = source.len();
        source.push(pt(0.70, 0.02, 0.80));
        spans.push((f_last, source.len()));

        let mut mask = vec![0u8; source.len()];
        let stats = mark_pose_corridor(
            &poses,
            [0.35, 0.0, 0.06],
            0.45,
            Some(&spans),
            &source,
            &mut mask,
        );
        assert!(stats.evaluated);
        assert_eq!(mask[op_idx], 1, "trailing operator on stairs must be removed");
        let tread_fp = tread_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert_eq!(tread_fp, 0, "stair treads/risers falsely removed: {tread_fp}");
    }

    // Floating multi-frame operator torso (dZ 0.25..1.55 m) and isolated mid-air speck
    // over a walked corridor are removed automatically, while floor, grounded wall,
    // grounded desk (dZ 0..0.75 m), and doorway lintel (dZ 1.85..2.2 m) remain intact.
    #[test]
    fn floating_ghosts_pruned_preserves_static_scene() {
        let poses: Vec<[f64; 3]> = (0..=12).map(|i| [i as f64 * 0.25, 0.0, 0.39]).collect();
        let mut pts = Vec::new();
        // Flat floor (z = 0.0) across corridor.
        for ix in -2..=32 {
            for iy in -12..=12 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }
        // Solid grounded wall at y = +0.95 (z = 0.05..2.25).
        let wall_start = pts.len();
        for ix in 0..=30 {
            for iz in 1..=22 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: 0.95,
                    z: iz as f32 * 0.10,
                });
            }
        }
        let wall_end = pts.len();
        // Grounded desk beside corridor at x in [1.0, 1.4], y in [-0.75, -0.45], z = 0.1..0.75.
        let desk_start = pts.len();
        for ix in 10..=14 {
            for iy in -7..=-5 {
                for iz in 1..=7 {
                    pts.push(LtMapPointXyz {
                        x: ix as f32 * 0.10,
                        y: iy as f32 * 0.10,
                        z: iz as f32 * 0.10,
                    });
                }
            }
        }
        let desk_end = pts.len();
        // Overhead doorway lintel at x = 2.0, y in [-0.8, 0.8], z = 1.85..2.25.
        let lintel_start = pts.len();
        for iy in -8..=8 {
            for iz in 19..=22 {
                pts.push(LtMapPointXyz {
                    x: 2.0,
                    y: iy as f32 * 0.10,
                    z: iz as f32 * 0.10,
                });
            }
        }
        let lintel_end = pts.len();
        // Floating operator torso hovering over walked path at x in [1.45, 1.65], y in [-0.15, 0.15],
        // z in [0.18, 1.52] (core legs + floating chest/head).
        let ghost_start = pts.len();
        for &ox in &[1.48_f32, 1.56, 1.64] {
            for &oy in &[-0.12_f32, 0.0, 0.12] {
                for iz in 2..=15 {
                    pts.push(LtMapPointXyz {
                        x: ox,
                        y: oy,
                        z: iz as f32 * 0.10,
                    });
                }
            }
        }
        // Post-DUFO isolated mid-air speck at (0.65, 0.05, 0.95..1.05).
        pts.push(LtMapPointXyz { x: 0.65, y: 0.05, z: 0.95 });
        pts.push(LtMapPointXyz { x: 0.65, y: 0.05, z: 1.05 });
        let ghost_end = pts.len();

        let static_before = wall_end - wall_start + desk_end - desk_start + lintel_end - lintel_start;
        let ghost_n = ghost_end - ghost_start;
        let orig = pts.clone();
        let stats = prune_floating_corridor_ghosts_xyz(&mut pts, &poses, 0.0);
        assert!(stats.evaluated);
        assert_eq!(
            stats.floating_removed as usize, ghost_n,
            "all floating operator torso & speck points must be removed"
        );
        // Verify every wall, desk, lintel, and floor point survived untouched.
        for &(a, b, label) in &[
            (0usize, wall_start, "floor"),
            (wall_start, wall_end, "wall"),
            (desk_start, desk_end, "desk"),
            (lintel_start, lintel_end, "lintel"),
        ] {
            let kept = orig[a..b].iter().filter(|p| pts.contains(p)).count();
            assert_eq!(kept, b - a, "all {label} points must survive");
        }
        assert!(static_before > 0);
    }
}
