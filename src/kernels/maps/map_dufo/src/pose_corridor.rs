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

use lingtu_map_io::common::{fast_map_with_capacity, FastHashMap};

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
const HALO_Z_ABOVE_M: f64 = 0.85;
const STATIC_CORROB_R_M: f64 = 0.10;
const MIN_KF_SEPARATION: usize = 2;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PoseCorridorStats {
    pub evaluated: bool,
    pub skip_reason: String,
    pub poses: usize,
    pub samples: usize,
    pub core_removed: u64,
    pub halo_removed: u64,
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
    let c = (v / CELL_M).floor() as i64;
    if c < -(MAX_CELL as i64) || c > MAX_CELL as i64 {
        return None;
    }
    Some(c as i32)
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
    // Keep temporary marker `2` during Stage 1/2 so Stage 2 static-corroboration checks
    // against surviving points ignore already-removed corridor points.
    const MASK_CORRIDOR: u8 = 2;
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

    for m in mask.iter_mut() {
        if *m == MASK_CORRIDOR {
            *m = 1;
        }
    }
    stats.removed = stats.core_removed + stats.halo_removed;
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
}
